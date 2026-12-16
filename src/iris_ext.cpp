/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "pxlw_iris_ext.h"
#include "pxlw_iris7_wrapper_priv.h"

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
  static android::sp<IIris> iris = nullptr;
  if (iris == nullptr) {
    iris = IIris::getService();
  }
  return iris;
}

void OnIrisRefreshCB(void *cookie) {
  auto *cb = static_cast<IrisSessionCallbacks *>(cookie);
  if (cb && cb->refresh) {
    cb->refresh(cb->cookie);
  }
}

bool OnIrisDsiClkCB(void *cookie, bool enable) {
  // LOCK INVARIANT: this runs on an Iris service thread and the host's
  // on_dsi_clk_enable acquires the primary display lock. It must never be
  // reached synchronously from a wrapper/HIDL call issued while Present holds
  // that lock — today that is safe because enable=false returns immediately
  // without locking and the service sends enable=true asynchronously after a
  // BypassToPt timeout.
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

// Parse sys.display.iris.memc_request into irisConfigureSet(258) payload.
// Accepted: "" / "0" / "off" -> off (return 0); "10,-1,50,-1,0,60" or space-separated.
// Returns nvals (>=0) or -1 on malformed input. vals[0]==0 with nvals>0 is also off.
int ParseMemcRequest(const char *prop, int32_t *vals, int max_vals) {
  if (!prop || !vals || max_vals <= 0 || !prop[0]) {
    return 0;
  }
  while (*prop == ' ' || *prop == '\t') {
    prop++;
  }
  if (!prop[0] || !strcasecmp(prop, "off") || !strcasecmp(prop, "0")) {
    return 0;
  }

  int n = 0;
  const char *p = prop;
  while (*p && n < max_vals) {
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
    vals[n++] = static_cast<int32_t>(v);
    p = end;
  }
  while (*p == ' ' || *p == '\t' || *p == ',') {
    p++;
  }
  if (*p) {
    return -1;
  }
  return n;
}

bool MemcRequestValsEqual(const int32_t *a, int na, const int32_t *b, int nb) {
  if (na != nb) {
    return false;
  }
  for (int i = 0; i < na; i++) {
    if (a[i] != b[i]) {
      return false;
    }
  }
  return true;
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

void Iris7Controller::SetHost(const IrisDisplayHost &host) {
  host_ = host;
}

void Iris7Controller::BeforeSetPowerMode(uint64_t display_id, IrisPowerMode mode, bool teardown) {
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

  // Pre-arm Iris7P PT bit-clk after panel on. Kernel iris_abyp_switch_proc requires
  // cached_clk_rate == bit_clk_list.rates[1]; without this, irisServiceModeSwitchBypassToPt
  // times out and display stays in SLEEP-ABYPASS.
  //
  // Skip re-arm on AOD Doze -> On when PT is already confirmed so fingerprint unlock
  // does not bounce DSI bit-clk and race the 120 Hz path.
  if (mode == IrisPowerMode::kOn) {
    const bool skip_pt_rearm =
        (prev_mode == IrisPowerMode::kDoze) && pt_confirmed_ && !pending_pt_;
    if (skip_pt_rearm) {
      ALOGI("Pxlw Iris7: skip auto-PT re-arm on Doze->On (PT already confirmed)");
    } else {
      uint64_t target = 0;
      if (ResolveDsiBitClk(host_, /*pt_rate=*/true, &target) && host_.set_dynamic_dsi_clk) {
        int err = 0;
        host_.set_dynamic_dsi_clk(host_.cookie, target, &err);
        ALOGI("Pxlw Iris7: post-On SetDynamicDSIClock target=%" PRIu64 " err=%d", target, err);
      } else {
        ALOGW("Pxlw Iris7: post-On SetDynamicDSIClock skipped (no supported DSI clock)");
      }
      pending_pt_ = true;
      pt_requested_ = false;
      pt_confirmed_ = false;
      pt_present_count_ = 0;
      pt_phase_ = 0;
      pt_phase_frame_ = 0;
      pt_attempts_ = 0;
    }
  } else if (mode == IrisPowerMode::kOff || mode == IrisPowerMode::kDozeSuspend) {
    pending_pt_ = false;
    pt_requested_ = false;
    pt_confirmed_ = false;
    pt_present_count_ = 0;
    pt_phase_ = 0;
    pt_attempts_ = 0;
  }

  if (mode != IrisPowerMode::kOn) {
    memc_on_ = false;
    memc_off_pending_ = false;
    memc_request_driven_ = false;
    memc_off_time_ns_ = 0;
    memc_video_frames_ = 0;
    memc_novideo_frames_ = 0;
    memc_request_backoff_ = 0;
    memc_request_nvals_ = 0;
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

  MaybeRequestPt();
  if (!MaybeRequestExplicitMemc(info)) {
    MaybeRequestVideoMemc(info);
  }
}

bool Iris7Controller::OnDsiClkEnabled() {
  uint64_t target = 0;
  bool ok = false;
  if (ResolveDsiBitClk(host_, /*pt_rate=*/true, &target) && host_.set_dynamic_dsi_clk) {
    int err = 0;
    ok = host_.set_dynamic_dsi_clk(host_.cookie, target, &err);
    ALOGI("Pxlw Iris7: SetIrisDynamicDsiClk enable=1 target=%" PRIu64 " err=%d", target, err);
  } else {
    ALOGW("Pxlw Iris7: SetIrisDynamicDsiClk enable=1 — no supported DSI clock");
  }

  if (host_.refresh) {
    host_.refresh(host_.cookie);
  }

  ALOGI("Pxlw Iris7: IrisNotifyDsiClkEnabled — re-arm auto-PT after service enable=1");
  pending_pt_ = true;
  pt_requested_ = false;
  pt_confirmed_ = false;
  pt_present_count_ = 0;
  pt_phase_ = 2;
  pt_phase_frame_ = 0;
  return ok;
}

void Iris7Controller::MaybeRequestPt() {
  if (!pending_pt_ || pt_requested_) {
    return;
  }
  if (pt_attempts_ >= kPtMaxAttempts) {
    pending_pt_ = false;
    ALOGW("Pxlw Iris7: auto-PT gave up after %u attempts", pt_attempts_);
    return;
  }

  pt_present_count_++;

  // Phase 0: bounce to default rate so SDM cannot short-circuit the next high-rate set.
  if (pt_phase_ == 0) {
    uint64_t bounce = 0;
    if (ResolveDsiBitClk(host_, /*pt_rate=*/false, &bounce) && host_.set_dynamic_dsi_clk) {
      int err = 0;
      host_.set_dynamic_dsi_clk(host_.cookie, bounce, &err);
      ALOGI("Pxlw Iris7: auto-PT phase0 bounce to default bit-clk %" PRIu64, bounce);
    } else {
      ALOGW("Pxlw Iris7: auto-PT phase0 skipped (no supported DSI clock)");
    }
    pt_phase_ = 1;
    pt_phase_frame_ = pt_present_count_;
    return;
  }

  // Phase 1: arm PT bit-clk.
  if (pt_phase_ == 1) {
    if (pt_present_count_ - pt_phase_frame_ < 2) {
      return;
    }
    uint64_t target = 0;
    if (ResolveDsiBitClk(host_, /*pt_rate=*/true, &target) && host_.set_dynamic_dsi_clk) {
      int err = 0;
      host_.set_dynamic_dsi_clk(host_.cookie, target, &err);
      ALOGI("Pxlw Iris7: auto-PT phase1 arm PT bit-clk %" PRIu64, target);
    } else {
      ALOGW("Pxlw Iris7: auto-PT phase1 skipped (no supported DSI clock)");
    }
    pt_phase_ = 2;
    pt_phase_frame_ = pt_present_count_;
    return;
  }

  // Phase 2: wait for dyn bit-clk kickoff to fill kernel cached_clk_rate.
  if (pt_phase_ == 2) {
    if (pt_present_count_ - pt_phase_frame_ < kPtLatchFrames) {
      return;
    }
    pt_phase_ = 3;
  }

  // Phase 3: irisConfigureSet(56, 0) -> BypassToPt.
  auto iris = GetIrisHal();
  if (iris == nullptr) {
    ALOGW("Pxlw Iris7: auto-PT IIris getService failed (retry)");
    pt_phase_ = 0;
    pt_phase_frame_ = pt_present_count_;
    return;
  }

  android::hardware::hidl_vec<int32_t> vals;
  vals.resize(1);
  vals[0] = 0;
  auto ret = iris->irisConfigureSet(56 /* IRIS_ANALOG_BYPASS_MODE */, vals);
  pt_attempts_++;
  pt_requested_ = true;
  pending_pt_ = false;
  if (!ret.isOk()) {
    ALOGE("Pxlw Iris7: auto-PT irisConfigureSet transport failed: %s",
          ret.description().c_str());
    return;
  }
  pt_confirmed_ = (int32_t(ret) == 0);
  ALOGI("Pxlw Iris7: auto-PT irisConfigureSet(56, 0) status=%d attempt=%u after %u presents",
        int32_t(ret), pt_attempts_, pt_present_count_);
}

bool Iris7Controller::MaybeRequestExplicitMemc(const IrisPresentInfo &info) {
  char prop[PROPERTY_VALUE_MAX] = {};
  property_get("sys.display.iris.memc_request", prop, "");
  prop[sizeof(prop) - 1] = '\0';

  int32_t req_vals[kMemcRequestMaxVals] = {};
  int req_n = ParseMemcRequest(prop, req_vals, kMemcRequestMaxVals);
  if (req_n < 0) {
    ALOGW("Pxlw Iris7: memc_request malformed '%s' — ignoring", prop);
    req_n = 0;
  }
  const bool want_on = (req_n > 0 && req_vals[0] != 0);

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
  } else if (enter_blocked && !memc_on_) {
    return true;
  } else if (!want_on) {
    if (memc_on_ || memc_off_pending_) {
      do_off = true;
      reason = memc_off_pending_ ? "off retry" : "request clear";
    } else {
      memc_request_driven_ = false;
      memc_request_nvals_ = 0;
      return false;
    }
  } else if (!memc_on_) {
    if (memc_request_backoff_ == 0 && !enter_blocked) {
      do_on = true;
      reason = "request";
    }
  } else if (!MemcRequestValsEqual(req_vals, req_n, memc_request_vals_, memc_request_nvals_)) {
    if (memc_request_backoff_ == 0 && !enter_blocked) {
      do_on = true;
      reason = "reconfigure";
    }
  } else {
    memc_request_driven_ = true;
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

  android::hardware::hidl_vec<int32_t> vals;
  if (do_off) {
    vals.resize(4);
    vals[0] = 0;
    vals[1] = -1;
    vals[2] = 0;
    vals[3] = -1;
  } else {
    vals.resize(static_cast<size_t>(req_n));
    for (int i = 0; i < req_n; i++) {
      vals[i] = req_vals[i];
    }
  }

  auto ret = iris->irisConfigureSet(258 /* SET_HDR_FORMAL */, vals);
  const int32_t status = ret.isOk() ? int32_t(ret) : INT32_MIN;
  if (status != 0) {
    if (!ret.isOk()) {
      ALOGE("Pxlw Iris7: memc_request irisConfigureSet transport failed: %s",
            ret.description().c_str());
    } else {
      ALOGW("Pxlw Iris7: memc_request %s rejected status=%d — backoff %u presents",
            do_on ? "ON" : "OFF", status, kMemcExitFrames);
    }
    if (do_off) {
      memc_off_pending_ = true;
      memc_request_driven_ = true;
    }
    memc_request_backoff_ = kMemcExitFrames;
    return true;
  }

  if (do_on) {
    memc_on_ = true;
    memc_request_driven_ = true;
    memc_off_pending_ = false;
    memc_request_nvals_ = req_n;
    for (int i = 0; i < req_n; i++) {
      memc_request_vals_[i] = req_vals[i];
    }
    memc_video_frames_ = 0;
    memc_novideo_frames_ = 0;
  } else {
    memc_on_ = false;
    memc_off_pending_ = false;
    memc_request_driven_ = false;
    memc_request_nvals_ = 0;
    memc_off_time_ns_ = systemTime(SYSTEM_TIME_MONOTONIC);
  }

  char payload[64] = {};
  size_t off = 0;
  for (size_t i = 0; i < vals.size() && off + 12 < sizeof(payload); i++) {
    int w = snprintf(payload + off, sizeof(payload) - off, "%s%d", i ? "," : "", vals[i]);
    if (w > 0) {
      off += static_cast<size_t>(w);
    }
  }
  ALOGI("Pxlw Iris7: memc_request %s irisConfigureSet(258, [%s]) status=%d (%s)",
        do_on ? "ON" : "OFF", payload, status, reason);
  return true;
}

void Iris7Controller::MaybeRequestVideoMemc(const IrisPresentInfo &info) {
  char prop[PROPERTY_VALUE_MAX] = {};
  property_get("persist.sys.display.iris.auto_memc", prop, "1");
  prop[sizeof(prop) - 1] = '\0';
  const bool kill = (prop[0] == '0');
  if (kill && !memc_on_) {
    return;
  }

  if (pending_pt_ || !pt_confirmed_) {
    return;
  }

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

  const bool eligible =
      info.video_present && info.video_layer_count == 1 && info.video_coverage >= kMemcMinVideoCoverage;
  const bool video = !kill && eligible && !info.hdr_content;
  if (video) {
    memc_video_frames_++;
    memc_novideo_frames_ = 0;
  } else {
    memc_novideo_frames_++;
    memc_video_frames_ = 0;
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

bool Iris7Controller::CanApplyPendingConfig() {
  if (memc_on_) {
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
