/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "pxlw_iris_ext.h"
#include "pxlw_iris7_wrapper_priv.h"

#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <utility>
#include <cerrno>
#include <cinttypes>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <strings.h>

#include <cutils/properties.h>
#include <log/log.h>
#include <utils/Timers.h>
#include <vendor/pixelworks/hardware/display/1.0/IIris.h>

using ::vendor::pixelworks::hardware::display::V1_0::IIris;

namespace pxlw_ext {
namespace {

constexpr size_t kMaxDsiClkRates = 8;

IrisSessionCallbacks g_session_cb = {};

pxlw::PxlwIris7Wrapper *GetIris7Wrapper() {
  return pxlw::AsIris7Wrapper(pxlw::PxlwIrisWrapper::GetInstance());
}

// IIris is registered in-process by libpwirisservicei7p — cache after first hit.
android::sp<IIris> GetIrisHal() {
  static std::mutex lock;
  static android::sp<IIris> iris;
  std::lock_guard<std::mutex> guard(lock);
  if (!iris) iris = IIris::tryGetService();
  return iris;
}

void OnIrisRefreshCB(void *cookie) {
  auto *cb = static_cast<IrisSessionCallbacks *>(cookie);
  if (cb && cb->refresh) {
    cb->refresh(cb->cookie);
  }
}

bool OnIrisDsiClkCB(void *cookie, bool enable) {
  // enable=true can also follow successful PT->ABYP. Only the display
  // state machine may arm a new wake. Type 56 runs outside the display lock.
  if (!enable) {
    ALOGI("Pxlw Iris7: SetIrisDynamicDsiClk enable=0 — no-op (keep PT bit-clk)");
    return true;
  }
  auto *cb = static_cast<IrisSessionCallbacks *>(cookie);
  if (!cb || !cb->on_dsi_clk_enable) {
    return false;
  }
  return cb->on_dsi_clk_enable(cb->cookie);
}

bool OnIrisPanelOscStateCB(void * /*cookie*/, bool /*enable*/) {
  return true;
}

void OnIrisApColorModeCB(void * /*cookie*/, bool /*enable*/) {}

bool ResolveDsiBitClk(const IrisDisplayHost &host, bool pt_rate, uint64_t *out_clk) {
  if (!out_clk) {
    return false;
  }

  char prop[PROPERTY_VALUE_MAX] = {};
  const char *prop_name = pt_rate ? "ro.vendor.display.iris.pt_bit_clk"
                                  : "ro.vendor.display.iris.default_bit_clk";
  property_get(prop_name, prop, "");
  prop[sizeof(prop) - 1] = '\0';
  if (prop[0] != '\0') {
    char *end = nullptr;
    errno = 0;
    unsigned long long val = strtoull(prop, &end, 10);
    const char *number = prop;
    while (*number == ' ' || *number == '\t') {
      number++;
    }
    if (*number != '-' && errno != ERANGE && end != prop && *end == '\0' && val > 0) {
      *out_clk = static_cast<uint64_t>(val);
      return true;
    }
    ALOGW("Pxlw Iris7: ignoring invalid %s='%s'", prop_name, prop);
  }

  if (!host.get_supported_dsi_clks) {
    return false;
  }

  uint64_t rates[kMaxDsiClkRates] = {};
  size_t count = 0;
  if (!host.get_supported_dsi_clks(host.cookie, rates, kMaxDsiClkRates, &count) || count == 0 ||
      count > kMaxDsiClkRates) {
    return false;
  }

  const size_t index = pt_rate && count > 1 ? 1 : 0;
  if (rates[index] == 0) {
    return false;
  }
  *out_clk = rates[index];
  return true;
}

enum class Sdr2HdrPath { kOff, kChip, kSoft };

// Mirrors pxlw::IrisService::parseSdr2hdrSetting + odm/etc/iris_configs.xml:
// - 267:0 or 267:3,0 -> OFF
// - 267:4,<gid> (gid >= 0) -> Chip SDR2HDR (AnalogBypassMode=0)
// - 267:5,<gid>,<ratio> (gid >= 0, nvals >= 3) -> SoftIris EDR (AnalogBypassMode=1;
//   nvals < 3 forces edr_ratio=0 inside IrisService, which disables EDR)
// - 267:3,<id>[,...] -> Id 31..33 are SoftIris EDR; other id > 0 are Chip SDR2HDR
Sdr2HdrPath ClassifySdr2HdrPath(const Iris7Controller::IrisRequestCmd &cmd) {
  if (cmd.type != 267 || cmd.nvals < 1) {
    return Sdr2HdrPath::kOff;
  }
  const int32_t mode = cmd.vals[0];
  if (mode == 0 || cmd.nvals < 2) {
    return Sdr2HdrPath::kOff;
  }
  const int32_t arg1 = cmd.vals[1];
  if (mode == 4) {
    return arg1 >= 0 ? Sdr2HdrPath::kChip : Sdr2HdrPath::kOff;
  }
  if (mode == 5) {
    return (arg1 >= 0 && cmd.nvals >= 3) ? Sdr2HdrPath::kSoft : Sdr2HdrPath::kOff;
  }
  if (mode == 3) {
    if (arg1 <= 0) {
      return Sdr2HdrPath::kOff;
    }
    if (arg1 >= 31 && arg1 <= 33) {
      return Sdr2HdrPath::kSoft;
    }
    return Sdr2HdrPath::kChip;
  }
  return Sdr2HdrPath::kOff;
}

// Parse sys.display.iris.memc_request into IrisRequestCmd entries.
// Accepted:
// - "" / "0" / "off" -> off (return 0)
// - Multi-command wire format: "258:40,-1,34,-1,3,60;267:3,17;273:1,3;47:13"
// - Legacy bare type-258 payload: "10,-1,50,-1,0,60" or space-separated (vals[0]==0 -> off)
// Returns command count (>=0) or -1 on malformed input.
int ParseMemcRequest(const char *prop, Iris7Controller::IrisRequestCmd *cmds, int max_cmds) {
  if (!prop || !cmds || max_cmds <= 0 || !prop[0]) {
    return 0;
  }
  while (*prop == ' ' || *prop == '\t') {
    prop++;
  }
  if (!prop[0] || !strcasecmp(prop, "off") || !strcasecmp(prop, "0")) {
    return 0;
  }

  bool has_typed_syntax = false;
  for (const char *scan = prop; *scan; scan++) {
    if (*scan == ':' || *scan == ';') {
      has_typed_syntax = true;
      break;
    }
  }

  if (!has_typed_syntax) {
    Iris7Controller::IrisRequestCmd &cmd = cmds[0];
    cmd = {};
    cmd.type = 258;
    const char *p = prop;
    while (*p && cmd.nvals < Iris7Controller::kMemcRequestMaxVals) {
      while (*p == ' ' || *p == '\t' || *p == ',') {
        p++;
      }
      if (!*p) {
        break;
      }
      char *end = nullptr;
      errno = 0;
      long v = strtol(p, &end, 10);
      if (end == p || errno == ERANGE || v < INT32_MIN || v > INT32_MAX) {
        return -1;
      }
      cmd.vals[cmd.nvals++] = static_cast<int32_t>(v);
      p = end;
    }
    while (*p == ' ' || *p == '\t' || *p == ',') {
      p++;
    }
    if (*p) {
      return -1;
    }
    if (cmd.nvals == 0 || cmd.vals[0] <= 0) {
      return 0;
    }
    return 1;
  }

  int ncmds = 0;
  const char *p = prop;
  while (*p) {
    while (*p == ' ' || *p == '\t') {
      p++;
    }
    if (!*p) {
      break;
    }
    if (ncmds >= max_cmds) {
      return -1;
    }

    char *end = nullptr;
    errno = 0;
    long t = strtol(p, &end, 10);
    if (end == p || errno == ERANGE || t < 0 || t > INT32_MAX) {
      return -1;
    }
    while (*end == ' ' || *end == '\t') {
      end++;
    }
    if (*end != ':') {
      return -1;
    }
    p = end + 1;

    Iris7Controller::IrisRequestCmd &cmd = cmds[ncmds];
    cmd = {};
    cmd.type = static_cast<int32_t>(t);

    while (*p && *p != ';') {
      while (*p == ' ' || *p == '\t' || *p == ',') {
        p++;
      }
      if (!*p || *p == ';') {
        break;
      }
      if (cmd.nvals >= Iris7Controller::kMemcRequestMaxVals) {
        return -1;
      }
      char *val_end = nullptr;
      errno = 0;
      long v = strtol(p, &val_end, 10);
      if (val_end == p || errno == ERANGE || v < INT32_MIN || v > INT32_MAX) {
        return -1;
      }
      cmd.vals[cmd.nvals++] = static_cast<int32_t>(v);
      p = val_end;
    }

    if (cmd.nvals == 0) {
      return -1;
    }
    ncmds++;
    if (*p == ';') {
      p++;
      while (*p == ' ' || *p == '\t') {
        p++;
      }
      if (!*p) {
        return -1;
      }
    }
  }

  // Strip externally supplied bypass commands before deciding demand or caching.
  // Keep only the last type-267 command so cached state never holds superseded
  // SDR2HDR/EDR paths. A batch of stock OFF commands is equivalent to clearing
  // the property.
  int kept = 0;
  int last_267_idx = -1;
  for (int i = 0; i < ncmds; ++i) {
    const Iris7Controller::IrisRequestCmd cmd = cmds[i];
    if (cmd.type == 56) continue;
    if (cmd.type == 267) {
      if (cmd.nvals < 1 || (cmd.nvals < 2 && cmd.vals[0] != 0)) return -1;
      if (last_267_idx >= 0) {
        cmds[last_267_idx] = cmd;
        continue;
      }
      last_267_idx = kept;
    }
    cmds[kept++] = cmd;
  }
  bool active = false;
  for (int i = 0; i < kept; ++i) {
    const auto &cmd = cmds[i];
    if (cmd.type == 267) {
      active |= ClassifySdr2HdrPath(cmd) != Sdr2HdrPath::kOff;
    } else {
      active |= cmd.vals[0] > 0;
    }
  }
  return active ? kept : 0;
}

int ReadRequest(Iris7Controller::IrisRequestCmd *cmds) {
  char prop[PROPERTY_VALUE_MAX] = {};
  property_get("sys.display.iris.memc_request", prop, "");
  return ParseMemcRequest(prop, cmds, Iris7Controller::kMemcRequestMaxCmds);
}

enum class Mode { kUnknown, kBypass, kPt, kBusy };

Mode ReadMode() {
  FILE *file = fopen("/sys/kernel/iris/display_mode", "re");
  if (!file) {
    ALOGW("Pxlw Iris7: display_mode open failed: %d", errno);
    return Mode::kUnknown;
  }
  char mode[64] = {};
  const bool ok = fgets(mode, sizeof(mode), file) != nullptr;
  fclose(file);
  if (!ok) return Mode::kUnknown;
  mode[strcspn(mode, "\r\n")] = 0;
  if (!strcmp(mode, "SLEEP-ABYPASS") || !strcmp(mode, "STANDBY-ABYPASS")) return Mode::kBypass;
  if (!strcmp(mode, "SINGLE-PT")) return Mode::kPt;
  return Mode::kBusy;  // Includes PT-SR, FRC, RFB, dual and unrecognized states.
}

bool IrisRequestCmdEqual(const Iris7Controller::IrisRequestCmd &a,
                         const Iris7Controller::IrisRequestCmd &b) {
  if (a.type != b.type || a.nvals != b.nvals) {
    return false;
  }
  for (int i = 0; i < a.nvals; i++) {
    if (a.vals[i] != b.vals[i]) {
      return false;
    }
  }
  return true;
}

bool MemcRequestCmdsEqual(const Iris7Controller::IrisRequestCmd *a, int na,
                          const Iris7Controller::IrisRequestCmd *b, int nb) {
  if (na != nb) {
    return false;
  }
  for (int c = 0; c < na; c++) {
    if (!IrisRequestCmdEqual(a[c], b[c])) {
      return false;
    }
  }
  return true;
}

bool HasExactRequestCmd(const Iris7Controller::IrisRequestCmd *cmds, int ncmds,
                        const Iris7Controller::IrisRequestCmd &target) {
  for (int i = 0; i < ncmds; i++) {
    if (IrisRequestCmdEqual(cmds[i], target)) {
      return true;
    }
  }
  return false;
}

bool HasRequestType(const Iris7Controller::IrisRequestCmd *cmds, int ncmds, int32_t type) {
  for (int i = 0; i < ncmds; i++) {
    if (cmds[i].type == type) {
      return true;
    }
  }
  return false;
}

bool ContainsType(const int32_t *types, int count, int32_t type) {
  for (int i = 0; i < count; i++) {
    if (types[i] == type) {
      return true;
    }
  }
  return false;
}

bool BuildOffPayload(int32_t type, android::hardware::hidl_vec<int32_t> *vals) {
  if (!vals || type == 56 /* IRIS_ANALOG_BYPASS_MODE: managed by auto-PT */) {
    return false;
  }
  if (type == 258) {
    vals->resize(4);
    (*vals)[0] = 0;
    (*vals)[1] = -1;
    (*vals)[2] = 0;
    (*vals)[3] = -1;
  } else if (type == 267) {
    vals->resize(2);
    (*vals)[0] = 3;
    (*vals)[1] = 0;
  } else {
    vals->resize(1);
    (*vals)[0] = 0;
  }
  return true;
}

int32_t SendIrisConfigureSet(const android::sp<IIris> &iris, int32_t type,
                             const android::hardware::hidl_vec<int32_t> &vals,
                             const char *op, const char *reason) {
  auto ret = iris->irisConfigureSet(type, vals);
  const int32_t status = ret.isOk() ? int32_t(ret) : INT32_MIN;
  char payload[128] = {};
  size_t off = 0;
  for (size_t i = 0; i < vals.size() && off + 14 < sizeof(payload); i++) {
    int w = snprintf(payload + off, sizeof(payload) - off, "%s%d", i ? "," : "", vals[i]);
    if (w > 0) {
      off += static_cast<size_t>(w);
    }
  }
  if (!ret.isOk()) {
    ALOGE("Pxlw Iris7: memc_request %s irisConfigureSet(%d, [%s]) transport failed: %s",
          op, type, payload, ret.description().c_str());
  } else if (status != 0) {
    ALOGW("Pxlw Iris7: memc_request %s irisConfigureSet(%d, [%s]) rejected status=%d (%s)",
          op, type, payload, status, reason);
  } else {
    ALOGI("Pxlw Iris7: memc_request %s irisConfigureSet(%d, [%s]) status=%d (%s)",
          op, type, payload, status, reason);
  }
  return status;
}

}  // namespace

bool IsIris7Available() {
  return GetIris7Wrapper() != nullptr;
}

void InitPrimaryDisplay(int32_t vsync_period_ns, uint32_t width, uint32_t height,
                        sdm::DisplayConfigVariableInfo *config,
                        const IrisSessionCallbacks &cb) {
  auto *iris_base = pxlw::PxlwIrisWrapper::GetInstance();
  if (!iris_base) {
    return;
  }

  g_session_cb = cb;
  iris_base->SetRefreshCB(&OnIrisRefreshCB, &g_session_cb);
  iris_base->SetDsiClkCB(&OnIrisDsiClkCB, &g_session_cb);
  iris_base->SetPanelOscStateCB(&OnIrisPanelOscStateCB, nullptr);
  iris_base->SetApColorModeCB(&OnIrisApColorModeCB, nullptr);

  if (auto *iris7 = pxlw::AsIris7Wrapper(iris_base)) {
    iris7->InitPrimaryDisplay(vsync_period_ns, width, height);
    if (config) {
      iris7->SetActiveConfig(0, 0, config);
    }
    ALOGI("Pxlw Iris7: InitPrimaryDisplay %ux%u @ %dns + callbacks + SetActiveConfig",
          width, height, vsync_period_ns);
  }
}

void OnActiveConfigApplied(uint32_t config, sdm::DisplayConfigVariableInfo *info) {
  if (!info) {
    return;
  }
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->SetActiveConfig(0, 0, static_cast<unsigned int>(config), info);
  }
}

void OnLayerCreated(uint64_t display_id, uint64_t layer_id) {
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->CreateLayer(static_cast<unsigned long>(display_id),
                       static_cast<unsigned long>(layer_id));
    iris7->SetLayerSetEmpty(0, 0, false);
  }
}

void OnLayerDestroyed(uint64_t display_id, uint64_t layer_id, bool layer_set_empty) {
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->DestroyLayer(static_cast<unsigned long>(display_id),
                        static_cast<unsigned long>(layer_id));
    if (layer_set_empty) {
      iris7->SetLayerSetEmpty(0, 0, true);
    }
  }
}

void OnLayerZOrder(uint64_t display_id, uint64_t layer_id, uint32_t z) {
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->SetLayerZOrder(static_cast<unsigned long>(display_id),
                          static_cast<unsigned long>(layer_id), z);
  }
}

void OnClientTarget(uint64_t display_id) {
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->SetClientTarget(static_cast<unsigned long>(display_id), -1);
  }
}

void OnLayerBuffer(uint64_t display_id, uint64_t layer_id, const native_handle_t *handle) {
  if (!handle) {
    return;
  }
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->SetLayerBuffer(static_cast<unsigned long>(display_id),
                          static_cast<unsigned long>(layer_id), handle, -1);
  }
}

void OnLayerCompositionType(uint64_t display_id, uint64_t layer_id, bool is_client) {
  if (auto *iris7 = GetIris7Wrapper()) {
    // Pixelworks LayerCompositionType: GPU=0, HWC=2 (types.hal).
    const int iris_comp = is_client ? 0 : 2;
    iris7->SetLayerCompositionType(static_cast<unsigned long>(display_id),
                                   static_cast<unsigned long>(layer_id), iris_comp);
  }
}

void OnLayerDisplayFrame(uint64_t display_id, uint64_t layer_id, hwc_rect_t frame) {
  if (auto *iris7 = GetIris7Wrapper()) {
    hwc_rect r = {frame.left, frame.top, frame.right, frame.bottom};
    iris7->SetLayerDisplayFrame(static_cast<unsigned long>(display_id),
                                static_cast<unsigned long>(layer_id), r);
  }
}

void OnLayerSourceCrop(uint64_t display_id, uint64_t layer_id, hwc_frect_t crop) {
  if (auto *iris7 = GetIris7Wrapper()) {
    hwc_rect r = {static_cast<int>(roundf(crop.left)), static_cast<int>(roundf(crop.top)),
                  static_cast<int>(roundf(crop.right)), static_cast<int>(roundf(crop.bottom))};
    iris7->SetLayerSourceCrop(static_cast<unsigned long>(display_id),
                              static_cast<unsigned long>(layer_id), r);
  }
}

void OnLayerTransform(uint64_t display_id, uint64_t layer_id, int32_t transform) {
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->SetLayerTransform(static_cast<unsigned long>(display_id),
                             static_cast<unsigned long>(layer_id), static_cast<int>(transform));
  }
}

// The vendor service can wait for several display frames and call back into HWC.
// Never join under the display lock or capture the display/controller in a worker.
struct Iris7Controller::PowerJob {
  explicit PowerJob(Transition action) : action(action) {}
  const Transition action;
  std::atomic<bool> cancelled{false};
  std::atomic<bool> done{false};
  Mode mode = Mode::kUnknown;  // Published by done.

  std::atomic<bool> retired{false};
  bool retry = false;  // Immutable after thread creation.

  bool FrcIdle(const android::sp<IIris> &iris) {
    // GET_IRIS_PWIL_MODE_STATE reads PWIL_STATUS. Even PT reports 8 until FRC is idle.
    android::hardware::hidl_vec<int32_t> query;
    query.resize(1);
    query[0] = 8;
    int32_t state = -1;
    auto ret = iris->irisConfigureGet(177, query, [&](int32_t status,
        const android::hardware::hidl_vec<int32_t> &result) {
      if (status == 0 && result.size() == 1) state = result[0];
    });
    return ret.isOk() && state == 2;
  }

  Mode Run() {
    using namespace std::chrono_literals;
    // Serialize across display recreation too. Only workers acquire this mutex.
    static std::mutex transition_lock;
    std::lock_guard<std::mutex> guard(transition_lock);
    if (retry) {
      for (int i = 0; i < 25 && !cancelled; ++i) std::this_thread::sleep_for(20ms);
    }
    if (cancelled) return Mode::kUnknown;
    const bool sleep = action == Transition::kSleep;
    Mode current = ReadMode();
    if (sleep || action == Transition::kProbe) {
      for (int i = 0; i < 20 && !cancelled &&
           (current == Mode::kBusy || current == Mode::kUnknown); ++i) {
        std::this_thread::sleep_for(50ms);
        current = ReadMode();
      }
    }
    if (sleep) {
      if (current != Mode::kPt) return current;
      constexpr auto debounce = 800ms;
      for (auto elapsed = 0ms; elapsed < debounce && !cancelled; elapsed += 20ms) {
        std::this_thread::sleep_for(20ms);
      }
    }
    if (cancelled || action == Transition::kProbe) return current;
    auto iris = GetIrisHal();
    for (int i = 0; !iris && !cancelled && i < 3; ++i) {
      std::this_thread::sleep_for(50ms);
      iris = GetIrisHal();
    }
    if (!iris || cancelled) return Mode::kUnknown;
    current = ReadMode();
    if (current != (sleep ? Mode::kPt : Mode::kBypass)) return current;
    IrisRequestCmd cmds[kMemcRequestMaxCmds] = {};
    if (sleep) {
      bool idle = false;
      for (int i = 0; i < 3 && !cancelled; ++i) {
        if (ReadRequest(cmds) != 0 || ReadMode() != Mode::kPt) return Mode::kUnknown;
        if (FrcIdle(iris)) {
          idle = true;
          break;
        }
        std::this_thread::sleep_for(50ms);
      }
      if (!idle || ReadMode() != Mode::kPt || ReadRequest(cmds) != 0) {
        ALOGW("Pxlw Iris7: idle PT not confirmed, skip ABYP");
        return Mode::kUnknown;
      }
    }
    android::hardware::hidl_vec<int32_t> vals;
    vals.resize(1);
    vals[0] = sleep ? 1 : 0;
    if (cancelled) return current;
    SendIrisConfigureSet(iris, 56, vals, sleep ? "ABYP" : "PT", sleep ? "idle" : "demand");
    const Mode target = sleep ? Mode::kBypass : Mode::kPt;
    // Cancellation suppresses consuming the result, not the vendor's queued command.
    // Keep the single-flight slot through readback once Type 56 was submitted.
    for (int i = 0; i < 35; ++i) {
      current = ReadMode();
      if (current == target) return current;
      std::this_thread::sleep_for(20ms);
    }
    if (cancelled) return Mode::kUnknown;
    ALOGW("Pxlw Iris7: type 56 readback timeout (target=%d)", vals[0]);
    return Mode::kUnknown;
  }
};

Iris7Controller::~Iris7Controller() {
  if (job_) {
    job_->retired = true;
    job_->cancelled = true;
  }
}

void Iris7Controller::StartTransition(Transition action) {
  job_ = std::make_shared<PowerJob>(action);
  job_->retry = (action == Transition::kProbe && wake_attempts_ > 1) ||
                (action == Transition::kSleep && sleep_attempts_ > 1);
  std::thread([job = job_, cb = g_session_cb] {
    job->mode = job->Run();
    job->done = true;
    // Session callback is process-wide, unlike the per-display host cookie.
    if (!job->retired && cb.refresh) cb.refresh(cb.cookie);
  }).detach();
}

void Iris7Controller::ResetPt() {
  pending_pt_ = false;
  pt_confirmed_ = false;
  pt_present_count_ = 0;
  pt_phase_ = 0;
  pt_phase_frame_ = 0;
  pt_clock_retries_ = 0;
}

void Iris7Controller::SetHost(const IrisDisplayHost &host) {
  host_ = host;
}

Iris7Controller::DsiClockSetResult Iris7Controller::RequestDsiClock(uint64_t clk_hz, int *out_err) {
  if (out_err) {
    *out_err = 0;
  }
  if (!host_.set_dynamic_dsi_clk) {
    return DsiClockSetResult::kUnsupported;
  }

  int err = 0;
  const bool accepted = host_.set_dynamic_dsi_clk(host_.cookie, clk_hz, &err);
  if (out_err) {
    *out_err = err;
  }

  // These values mirror the stable DisplayError ordinals carried by the legacy int callback.
  switch (err) {
    case 2:  // kErrorNotSupported after a supported-rate query means current state deferred it.
      return DsiClockSetResult::kDeferred;
    case 3:  // kErrorPermission
      return DsiClockSetResult::kPanelInactive;
    case 7:  // kErrorParameters
      return DsiClockSetResult::kInvalidTarget;
    case 19:  // kErrorDeviceRemoved
      return DsiClockSetResult::kFailed;
    case 21:  // kErrorDeferred
      return DsiClockSetResult::kDeferred;
    default:
      return accepted ? DsiClockSetResult::kQueued : DsiClockSetResult::kFailed;
  }
}

void Iris7Controller::HandleDsiClockFailure(DsiClockSetResult result, const char *phase) {
  if (result == DsiClockSetResult::kPanelInactive || result == DsiClockSetResult::kDeferred) {
    ALOGW("Pxlw Iris7: auto-PT %s waiting for display state (clock result=%u)", phase,
          static_cast<unsigned>(result));
    return;
  }
  if (result == DsiClockSetResult::kUnsupported ||
      result == DsiClockSetResult::kInvalidTarget) {
    pending_pt_ = false;
    ALOGE("Pxlw Iris7: auto-PT stopped at %s (clock result=%u)", phase,
          static_cast<unsigned>(result));
    return;
  }
  if (result == DsiClockSetResult::kFailed) {
    pt_clock_retries_++;
    if (pt_clock_retries_ >= kPtMaxAttempts) {
      pending_pt_ = false;
      ALOGE("Pxlw Iris7: auto-PT stopped at %s after %u clock failures", phase,
            pt_clock_retries_);
    } else {
      ALOGW("Pxlw Iris7: auto-PT %s clock request failed (retry %u/%u)", phase,
            pt_clock_retries_, kPtMaxAttempts);
    }
  }
}

void Iris7Controller::BeforeSetPowerMode(uint64_t display_id, IrisPowerMode mode, bool teardown) {
  // Repeated ON notifications must not cancel an active request.
  if (job_ && (teardown || mode != IrisPowerMode::kOn || !panel_on_)) {
    job_->cancelled = true;
  }
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->BeforeSetPowerMode(static_cast<unsigned long>(display_id), static_cast<int>(mode),
                              teardown);
  }
}

void Iris7Controller::AfterSetPowerMode(uint64_t display_id, IrisPowerMode prev_mode,
                                        IrisPowerMode mode, bool teardown, bool power_mode_ok) {
  auto *iris7 = GetIris7Wrapper();
  if (!iris7) {
    return;
  }

  iris7->AfterSetPowerMode(static_cast<unsigned long>(display_id), static_cast<int>(mode),
                           teardown);
  if (!power_mode_ok) {
    return;
  }

  // A redundant ON must not orphan an active session or prevent its OFF.
  if (panel_on_ && mode == IrisPowerMode::kOn) return;
  panel_on_ = mode == IrisPowerMode::kOn;
  idle_checked_ = false;
  abyp_confirmed_ = false;
  wake_attempts_ = 0;
  sleep_attempts_ = 0;
  demand_ = false;
  wake_failed_ = false;
  // Re-probe on active present, including Doze->On. Existing PT skips DSI bounce.
  ResetPt();
  if (mode == IrisPowerMode::kOff) pq_resets_.clear();
  config_hold_ = false;
  config_retry_ns_ = 0;
  if (!panel_on_) {
    memc_on_ = false;
    memc_off_pending_ = false;
    memc_request_driven_ = false;
    memc_off_time_ns_ = 0;
    memc_video_frames_ = 0;
    memc_novideo_frames_ = 0;
    memc_request_backoff_ = 0;
    memc_request_ncmds_ = 0;
  }
}

void Iris7Controller::BeforeCommitLayerStack(int &bc0, int &bc1, int &bc2) {
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->BeforeCommitLayerStack(0, 0, bc0, bc1, bc2);
  }
}

void Iris7Controller::AfterCommitLayerStack(int bc0, int bc1) {
  if (auto *iris7 = GetIris7Wrapper()) {
    iris7->AfterCommitLayerStack(0, 0, bc0, bc1);
  }
}

void Iris7Controller::OnPostCommitPresent(const IrisPresentInfo &info) {
  auto *iris7 = GetIris7Wrapper();
  if (!iris7) {
    return;
  }

  if (info.layer_stack) {
    // The vendor wrapper touches out[0..1] (8 bytes); a branch may rewrite out[0].
    int build_out[2] = {};
    iris7->BuildLayerStack(0, 0, info.layer_stack, build_out);
    bool present_flag = false;
    iris7->Present(0, 0, present_flag, info.layer_stack);
    iris7->PresentDisplay(static_cast<unsigned long>(info.display_id));
  }

  if (!panel_on_ || info.display_id != 0) return;

  IrisRequestCmd cmds[kMemcRequestMaxCmds] = {};
  const int count = ReadRequest(cmds);
  const bool stable = !info.pending_config && !info.rr_pending;
  // A real submission was held by CanApplyPendingConfig(). Do not interrupt
  // FRC merely because a future refresh-rate change has been scheduled.
  if (stable) {
    config_hold_ = false;
    config_retry_ns_ = 0;
  } else if (config_hold_ && memc_on_ && !SuspendMemcForConfig()) {
    return;
  }
  if (pt_confirmed_ && !pq_resets_.empty()) RetryPqResets(cmds, count);
  const bool video = count == 0 && !info.hdr_content && info.video_present &&
                     info.video_layer_count == 1 && info.video_coverage >= kMemcMinVideoCoverage &&
                     property_get_bool("persist.sys.display.iris.auto_memc", true);
  if (video && (stable || memc_on_)) {
    if (memc_video_frames_ < kMemcEnterFrames) ++memc_video_frames_;
    memc_novideo_frames_ = 0;
  } else {
    memc_video_frames_ = 0;
    if (memc_novideo_frames_ < kMemcExitFrames) ++memc_novideo_frames_;
  }
  const bool demand = count > 0 || (video && memc_video_frames_ >= kMemcEnterFrames);
  const bool block_sleep = count != 0 || video || info.hdr_content || !stable || !pq_resets_.empty();
  // Timing-only changes on the desktop do not invalidate confirmed ABYP.
  if (block_sleep && !abyp_confirmed_) idle_checked_ = false;
  const bool request_changed = count >= 0 &&
      !MemcRequestCmdsEqual(cmds, count, demand_cmds_, demand_ncmds_);
  if (request_changed) {
    demand_ncmds_ = count;
    for (int i = 0; i < count; ++i) demand_cmds_[i] = cmds[i];
  }
  if (demand != demand_ || request_changed) {
    demand_ = demand;
    wake_failed_ = false;
    wake_attempts_ = 0;
    sleep_attempts_ = 0;
    if (!demand && pending_pt_) ResetPt();
  }
  if (job_) {
    const bool sleep = job_->action == Transition::kSleep;
    if (sleep ? block_sleep : !demand) job_->cancelled = true;
    if (!job_->done) return;
    auto finished = std::move(job_);
    ResetPt();
    abyp_confirmed_ = false;
    if (!finished->cancelled) {
      pt_confirmed_ = finished->mode == Mode::kPt;
      abyp_confirmed_ = finished->mode == Mode::kBypass;
      if (finished->action == Transition::kProbe && abyp_confirmed_) {
        pending_pt_ = true;
      } else if (!sleep && !pt_confirmed_) {
        wake_failed_ = true;
        ALOGW("Pxlw Iris7: PT unavailable (attempt %u/3)", wake_attempts_);
      } else if (sleep && abyp_confirmed_) {
        ALOGI("Pxlw Iris7: ABYP confirmed");
      }
      if (sleep && !abyp_confirmed_) {
        idle_checked_ = sleep_attempts_ >= 3;
        ALOGW("Pxlw Iris7: ABYP not confirmed (attempt %u/3)", sleep_attempts_);
      }
    } else {
      if (sleep && sleep_attempts_ > 0) --sleep_attempts_;
      // Cancellation never proves what an already submitted HAL command did.
      // Preserve the single-flight job until done, discard its state and re-probe.
      idle_checked_ = false;
    }
  }
  if (demand && !pt_confirmed_) {
    if (!stable) return;
    if (wake_failed_) {
      if (wake_attempts_ >= 3) return;
      wake_failed_ = false;
    }
    if (!pending_pt_) {
      ++wake_attempts_;
      StartTransition(Transition::kProbe);
    } else {
      MaybeRequestPt();
      if (!job_ && !pending_pt_) {
        wake_failed_ = true;
        if (wake_attempts_ < 3) {
          ++wake_attempts_;
          wake_failed_ = false;
          StartTransition(Transition::kProbe);
        }
      }
      if (pending_pt_ && host_.refresh) host_.refresh(host_.cookie);
    }
    return;
  }
  // Malformed requests must still release the previous session and VRR hold.
  if (pt_confirmed_ && !MaybeRequestExplicitMemc(info, cmds, count > 0 ? count : 0)) {
    MaybeRequestVideoMemc(info, video);
  }
  if (!block_sleep && !abyp_confirmed_ && !idle_checked_ && sleep_attempts_ < 3 &&
      !memc_on_ && !memc_off_pending_ && !memc_request_driven_ && pq_resets_.empty()) {
    idle_checked_ = true;
    ++sleep_attempts_;
    StartTransition(Transition::kSleep);
  }
}

bool Iris7Controller::OnDsiClkEnabled() {
  // Acknowledge the service's post-bypass callback without rearming Auto-PT.
  uint64_t target = 0;
  return panel_on_ && ResolveDsiBitClk(host_, /*pt_rate=*/true, &target);
}

void Iris7Controller::MaybeRequestPt() {
  if (pt_present_count_ >= kPtLatchFrames + 32) {
    pending_pt_ = false;
    ALOGW("Pxlw Iris7: PT clock request timed out");
    return;
  }
  pt_present_count_++;

  // Phase 0: request the default rate. Advance only when the legacy host callback
  // reports success; a separate committed-clock readback is unavailable here.
  if (pt_phase_ == 0) {
    uint64_t bounce = 0;
    if (!ResolveDsiBitClk(host_, /*pt_rate=*/false, &bounce)) {
      ALOGW("Pxlw Iris7: auto-PT phase0 waiting for supported default DSI clock");
      return;
    }
    int err = 0;
    DsiClockSetResult result = RequestDsiClock(bounce, &err);
    ALOGI("Pxlw Iris7: auto-PT phase0 default bit-clk=%" PRIu64 " result=%u err=%d",
          bounce, static_cast<unsigned>(result), err);
    if (result != DsiClockSetResult::kQueued) {
      HandleDsiClockFailure(result, "phase0");
      return;
    }
    pt_phase_ = 1;
    pt_phase_frame_ = pt_present_count_;
    return;
  }

  // Phase 1: allow the default-clock request to settle before requesting PT.
  // The legacy host callback has no committed-clock readback.
  if (pt_phase_ == 1) {
    const uint32_t elapsed = pt_present_count_ - pt_phase_frame_;
    if (elapsed < 2) {
      return;
    }

    uint64_t target = 0;
    if (!ResolveDsiBitClk(host_, /*pt_rate=*/true, &target)) {
      ALOGW("Pxlw Iris7: auto-PT phase1 waiting for supported PT DSI clock");
      return;
    }
    int err = 0;
    DsiClockSetResult result = RequestDsiClock(target, &err);
    ALOGI("Pxlw Iris7: auto-PT phase1 PT bit-clk=%" PRIu64 " result=%u err=%d",
          target, static_cast<unsigned>(result), err);
    if (result != DsiClockSetResult::kQueued) {
      HandleDsiClockFailure(result, "phase1");
      return;
    }
    pt_phase_ = 2;
    pt_phase_frame_ = pt_present_count_;
    return;
  }

  // Phase 2: wait after the PT request. The legacy host API cannot read back the
  // committed clock, so this is a settling window rather than physical confirmation.
  if (pt_phase_ == 2) {
    if (pt_present_count_ - pt_phase_frame_ < kPtLatchFrames) {
      return;
    }
    ALOGI("Pxlw Iris7: PT clock settling window elapsed (no host clock readback)");
    pt_phase_ = 4;
  }

  pending_pt_ = false;
  abyp_confirmed_ = false;
  StartTransition(Transition::kWake);
}

// Keep pending resets separate from the active command cache. A later request
// for the same type owns it until it is released or successfully reprogrammed.
void Iris7Controller::ResetUnusedPq(const IrisRequestCmd *next, int count, const char *reason) {
  auto iris = GetIrisHal();
  int32_t seen[kMemcRequestMaxCmds] = {};
  int nseen = 0;
  for (int i = 0; i < memc_request_ncmds_; ++i) {
    const int32_t type = memc_request_cmds_[i].type;
    if (type == 258 || HasRequestType(next, count, type) || ContainsType(seen, nseen, type) ||
        pq_resets_.count(type)) continue;
    seen[nseen++] = type;
    android::hardware::hidl_vec<int32_t> vals;
    if (!BuildOffPayload(type, &vals)) continue;
    if (!iris || SendIrisConfigureSet(iris, type, vals, "OFF", reason) != 0) {
      pq_resets_[type] = {1, systemTime(SYSTEM_TIME_MONOTONIC) + kMemcUnwindNs};
    } else {
      pq_resets_.erase(type);
    }
  }
  if (!pq_resets_.empty() && host_.refresh) host_.refresh(host_.cookie);
}

void Iris7Controller::RetryPqResets(const IrisRequestCmd *next, int count) {
  constexpr unsigned kMaxAttempts = 3;
  const int64_t now = systemTime(SYSTEM_TIME_MONOTONIC);
  bool refresh = false;
  for (auto it = pq_resets_.begin(); it != pq_resets_.end();) {
    const int32_t type = it->first;
    auto &reset = it->second;
    if (HasRequestType(next, count, type) || reset.attempts >= kMaxAttempts) {
      ++it;
      continue;
    }
    if (now >= reset.retry_ns) {
      android::hardware::hidl_vec<int32_t> vals;
      auto iris = GetIrisHal();
      if (iris && BuildOffPayload(type, &vals) &&
          SendIrisConfigureSet(iris, type, vals, "OFF", "PQ retry") == 0) {
        it = pq_resets_.erase(it);
        continue;
      }
      ++reset.attempts;
      reset.retry_ns = now + kMemcUnwindNs;
      if (reset.attempts == kMaxAttempts) ALOGW("Pxlw Iris7: keep PT, PQ OFF failed: %d", type);
    }
    refresh |= reset.attempts < kMaxAttempts;
    ++it;
  }
  if (refresh && host_.refresh) host_.refresh(host_.cookie);
}

bool Iris7Controller::MaybeRequestExplicitMemc(const IrisPresentInfo &info,
                                                const IrisRequestCmd *req_cmds, int req_n) {
  const bool want_on = (req_n > 0);

  if (!want_on && !memc_request_driven_) {
    return false;
  }

  if (pending_pt_ || !pt_confirmed_) {
    return true;
  }

  const int active_config = info.active_config;
  const bool active_changed = (memc_last_config_ >= 0 && active_config != memc_last_config_);
  memc_last_config_ = active_config;
  const bool enter_blocked = info.pending_config || info.rr_pending || active_changed;
  const bool force_off_timing = active_changed;

  if (memc_request_backoff_ > 0) {
    memc_request_backoff_--;
  }

  bool do_off = false;
  bool do_on = false;
  const char *reason = "";

  if (force_off_timing && memc_on_) {
    do_off = true;
    reason = "timing applied";
  } else if (!want_on) {
    if (memc_on_ || memc_off_pending_ || memc_request_driven_) {
      if (!memc_off_pending_ || memc_request_backoff_ == 0) {
        do_off = true;
        reason = memc_off_pending_ ? "off retry" : "request clear";
      }
    } else {
      memc_request_driven_ = false;
      memc_request_ncmds_ = 0;
      return false;
    }
  } else if (enter_blocked && !memc_on_) {
    return true;
  } else if (!memc_request_driven_) {
    if (memc_request_backoff_ == 0 && !enter_blocked) {
      do_on = true;
      reason = "request";
    }
  } else if (!MemcRequestCmdsEqual(req_cmds, req_n, memc_request_cmds_, memc_request_ncmds_)) {
    if (memc_request_backoff_ == 0 && !enter_blocked) {
      do_on = true;
      reason = "reconfigure";
    }
  } else {
    return true;
  }

  if (!do_on && !do_off) {
    return true;
  }

  auto iris = GetIrisHal();
  if (iris == nullptr) {
    ALOGW("Pxlw Iris7: memc_request IIris getService failed");
    return true;
  }

  if (do_off) {
    bool memc_reset_failed = false;
    android::hardware::hidl_vec<int32_t> vals;
    if (memc_on_ || memc_off_pending_) {
      BuildOffPayload(258, &vals);
      if (SendIrisConfigureSet(iris, 258, vals, "OFF", reason) != 0) {
        memc_reset_failed = true;
      } else {
        if (memc_on_) {
          memc_off_time_ns_ = systemTime(SYSTEM_TIME_MONOTONIC);
        }
        memc_on_ = false;
      }
    }
    ResetUnusedPq(nullptr, 0, reason);
    if (memc_reset_failed) {
      memc_off_pending_ = true;
      memc_request_driven_ = true;
      memc_request_backoff_ = kMemcExitFrames;
      return true;
    }
    memc_on_ = false;
    memc_off_pending_ = false;
    memc_request_driven_ = false;
    memc_request_ncmds_ = 0;
    return true;
  }

  // If MEMC (258) is active (from auto-video or a previous explicit request) and the new
  // request omits 258, turn off 258 first so hardware FRC stays in sync with memc_on_.
  if (memc_on_ && !HasRequestType(req_cmds, req_n, 258)) {
    android::hardware::hidl_vec<int32_t> off_vals;
    BuildOffPayload(258, &off_vals);
    if (SendIrisConfigureSet(iris, 258, off_vals, "OFF", reason) != 0) {
      memc_request_backoff_ = kMemcExitFrames;
      return true;
    }
    memc_off_time_ns_ = systemTime(SYSTEM_TIME_MONOTONIC);
    memc_on_ = false;
  }

  if (memc_request_driven_) ResetUnusedPq(req_cmds, req_n, "reconfigure");

  IrisRequestCmd applied_cmds[kMemcRequestMaxCmds] = {};
  int applied_n = 0;
  bool memc_258_failed = false;
  bool transport_failed = false;
  bool new_memc_on = memc_on_;
  bool has_prev_267 = false;
  IrisRequestCmd prev_267_cmd = {};
  Sdr2HdrPath active_267_path = Sdr2HdrPath::kOff;
  if (memc_request_driven_) {
    for (int i = 0; i < memc_request_ncmds_; ++i) {
      if (memc_request_cmds_[i].type == 267) {
        has_prev_267 = true;
        prev_267_cmd = memc_request_cmds_[i];
        active_267_path = ClassifySdr2HdrPath(memc_request_cmds_[i]);
        break;
      }
    }
  }
  for (int c = 0; c < req_n; c++) {
    const IrisRequestCmd &cmd = req_cmds[c];
    if (memc_request_driven_ && cmd.type != 258 && !pq_resets_.count(cmd.type) &&
        HasExactRequestCmd(memc_request_cmds_, memc_request_ncmds_, cmd)) {
      applied_cmds[applied_n++] = cmd;
      if (cmd.type == 267) {
        active_267_path = ClassifySdr2HdrPath(cmd);
      }
      continue;
    }

    // IrisService rejects direct Chip SDR2HDR (AnalogBypassMode=0) <-> SoftIris EDR
    // (AnalogBypassMode=1) transitions; close any active or lingering path first on
    // the FIFO looper before enabling the target path.
    const Sdr2HdrPath next_267_path =
        cmd.type == 267 ? ClassifySdr2HdrPath(cmd) : Sdr2HdrPath::kOff;
    bool pre_closed_267 = false;
    if (cmd.type == 267 && next_267_path != Sdr2HdrPath::kOff &&
        ((active_267_path != Sdr2HdrPath::kOff && active_267_path != next_267_path) ||
         pq_resets_.count(267) != 0)) {
      android::hardware::hidl_vec<int32_t> off_vals;
      BuildOffPayload(267, &off_vals);
      const char *off_reason =
          pq_resets_.count(267) != 0 ? "sdr2hdr pending reset" : "sdr2hdr path switch";
      const int32_t off_status = SendIrisConfigureSet(iris, 267, off_vals, "OFF", off_reason);
      if (off_status != 0) {
        transport_failed = true;
        if (has_prev_267) {
          applied_cmds[applied_n++] = prev_267_cmd;
        }
        continue;
      }
      active_267_path = Sdr2HdrPath::kOff;
      has_prev_267 = false;
      pq_resets_.erase(267);
      pre_closed_267 = true;
    }

    android::hardware::hidl_vec<int32_t> vals;
    vals.resize(static_cast<size_t>(cmd.nvals));
    for (int i = 0; i < cmd.nvals; i++) {
      vals[i] = cmd.vals[i];
    }
    int32_t status = SendIrisConfigureSet(iris, cmd.type, vals, "ON", reason);
    // Recover once if HAL rejected 267 because of an untracked active path (e.g. set
    // externally via irisConfig or retained across Doze->On after cache clear).
    if (cmd.type == 267 && next_267_path != Sdr2HdrPath::kOff && !pre_closed_267 &&
        status != 0 && status != INT32_MIN) {
      android::hardware::hidl_vec<int32_t> off_vals;
      BuildOffPayload(267, &off_vals);
      const int32_t off_status =
          SendIrisConfigureSet(iris, 267, off_vals, "OFF", "sdr2hdr conflict recovery");
      if (off_status != 0) {
        transport_failed = true;
        if (has_prev_267) {
          applied_cmds[applied_n++] = prev_267_cmd;
        }
        continue;
      }
      active_267_path = Sdr2HdrPath::kOff;
      has_prev_267 = false;
      pq_resets_.erase(267);
      status = SendIrisConfigureSet(iris, cmd.type, vals, "ON", "sdr2hdr conflict retry");
    }
    if (status == 0) {
      applied_cmds[applied_n++] = cmd;
      pq_resets_.erase(cmd.type);
      if (cmd.type == 258) {
        new_memc_on = (cmd.nvals > 0 && cmd.vals[0] > 0);
      } else if (cmd.type == 267) {
        active_267_path = next_267_path;
        has_prev_267 = true;
        prev_267_cmd = cmd;
      }
    } else if (status == INT32_MIN) {
      transport_failed = true;
      if (cmd.type == 258) {
        memc_258_failed = true;
      }
    } else if (cmd.type == 258) {
      memc_258_failed = true;
    } else {
      // Non-258 command explicitly rejected by HAL: record so we do not retry every 16 frames.
      applied_cmds[applied_n++] = cmd;
    }
  }

  if (applied_n == 0) {
    memc_request_backoff_ = kMemcExitFrames;
    return true;
  }

  if (memc_on_ && !new_memc_on) {
    memc_off_time_ns_ = systemTime(SYSTEM_TIME_MONOTONIC);
  }
  memc_on_ = new_memc_on;
  memc_request_driven_ = true;
  memc_off_pending_ = false;
  if (memc_258_failed || transport_failed) {
    memc_request_backoff_ = kMemcExitFrames;
  }
  memc_request_ncmds_ = applied_n;
  for (int c = 0; c < applied_n; c++) {
    memc_request_cmds_[c] = applied_cmds[c];
  }
  memc_video_frames_ = 0;
  memc_novideo_frames_ = 0;
  return true;
}

void Iris7Controller::MaybeRequestVideoMemc(const IrisPresentInfo &info, bool video) {
  const bool kill = !property_get_bool("persist.sys.display.iris.auto_memc", true);
  if (kill && !memc_on_) return;

  const int active_config = info.active_config;
  const bool active_changed = (memc_last_config_ >= 0 && active_config != memc_last_config_);
  memc_last_config_ = active_config;
  const bool enter_blocked = info.pending_config || info.rr_pending || active_changed;
  const bool force_off_timing = active_changed;

  if (enter_blocked && !memc_on_) {
    memc_video_frames_ = 0;
    memc_novideo_frames_ = 0;
    return;
  }

  const bool want_on = video && !memc_on_ && !enter_blocked && memc_video_frames_ >= kMemcEnterFrames;
  const bool off_retry_due =
      memc_off_pending_ &&
      (memc_video_frames_ >= kMemcExitFrames || memc_novideo_frames_ >= kMemcExitFrames);
  const bool want_off =
      memc_on_ && (kill || force_off_timing || off_retry_due ||
                   (!video && memc_novideo_frames_ >= kMemcExitFrames));
  if (!want_on && !want_off) {
    return;
  }

  auto iris = GetIrisHal();
  if (iris == nullptr) {
    ALOGW("Pxlw Iris7: auto-MEMC IIris getService failed");
    return;
  }

  android::hardware::hidl_vec<int32_t> vals;
  if (want_on) {
    constexpr int32_t kVideoScene = 1;
    constexpr int32_t kMemcLevel = 3;
    constexpr int32_t kSceneBitfield = kVideoScene | (kMemcLevel << 8);  // 0x301
    vals.resize(6);
    vals[0] = 10;
    vals[1] = -1;
    vals[2] = kSceneBitfield;
    vals[3] = -1;
    vals[4] = -1;
    vals[5] = 60;
  } else {
    vals.resize(4);
    vals[0] = 0;
    vals[1] = -1;
    vals[2] = 0;
    vals[3] = -1;
  }

  auto ret = iris->irisConfigureSet(258 /* SET_HDR_FORMAL */, vals);
  const int32_t status = ret.isOk() ? int32_t(ret) : INT32_MIN;
  if (status != 0) {
    if (!ret.isOk()) {
      ALOGE("Pxlw Iris7: auto-MEMC irisConfigureSet transport failed: %s",
            ret.description().c_str());
    } else {
      ALOGW("Pxlw Iris7: auto-MEMC %s rejected status=%d — will retry after a full "
            "enter/exit window",
            want_on ? "ON" : "OFF", status);
    }
    if (want_off) {
      memc_off_pending_ = true;
    }
    memc_video_frames_ = 0;
    memc_novideo_frames_ = 0;
    return;
  }

  memc_on_ = want_on;
  memc_off_pending_ = false;
  if (want_off) {
    memc_off_time_ns_ = systemTime(SYSTEM_TIME_MONOTONIC);
  }
  ALOGI("Pxlw Iris7: auto-MEMC %s irisConfigureSet(258, formal=%d scene=0x%x fps=%d) "
        "status=%d video_frames=%u%s",
        want_on ? "ON" : "OFF", vals[0], vals[2],
        want_on && vals.size() > 5 ? vals[5] : 0, status,
        want_on ? memc_video_frames_ : memc_novideo_frames_,
        (want_off && kill)              ? " (kill-switch)"
        : (want_off && force_off_timing) ? " (timing applied)"
        : (want_off && off_retry_due)   ? " (off retry)"
        : (want_off && !video)          ? " (no video)"
                                        : "");
}

// Shared by explicit and auto-video sessions. Only suspend 258: preserve PQ
// ownership and remove the cached 258 so the latest request can replay it.
bool Iris7Controller::SuspendMemcForConfig() {
  const int64_t now = systemTime(SYSTEM_TIME_MONOTONIC);
  if (now < config_retry_ns_) return false;
  auto iris = GetIrisHal();
  android::hardware::hidl_vec<int32_t> vals;
  BuildOffPayload(258, &vals);
  if (!iris || SendIrisConfigureSet(iris, 258, vals, "OFF", "config pending") != 0) {
    config_retry_ns_ = now + kMemcUnwindNs;
    return false;
  }
  memc_off_time_ns_ = systemTime(SYSTEM_TIME_MONOTONIC);
  memc_on_ = false;
  memc_off_pending_ = false;
  memc_video_frames_ = memc_novideo_frames_ = 0;
  int kept = 0;
  for (int i = 0; i < memc_request_ncmds_; ++i) {
    if (memc_request_cmds_[i].type != 258) memc_request_cmds_[kept++] = memc_request_cmds_[i];
  }
  memc_request_ncmds_ = kept;
  memc_request_driven_ = kept != 0;
  return true;
}

bool Iris7Controller::CanApplyPendingConfig() {
  if (memc_on_) {
    config_hold_ = true;
    if (host_.refresh) {
      host_.refresh(host_.cookie);
    }
    return false;
  }
  if (memc_off_time_ns_ &&
      (systemTime(SYSTEM_TIME_MONOTONIC) - memc_off_time_ns_) < kMemcUnwindNs) {
    if (host_.refresh) {
      host_.refresh(host_.cookie);
    }
    return false;
  }
  return true;
}

}  // namespace pxlw_ext
