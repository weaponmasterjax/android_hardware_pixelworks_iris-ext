/*
 * SPDX-FileCopyrightText: 2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>

#include <cutils/native_handle.h>
#include <hardware/hwcomposer_defs.h>

namespace sdm {
struct DisplayConfigVariableInfo;
struct LayerStack;
}  // namespace sdm

namespace pxlw_ext {

// Mirrors HWC2_POWER_MODE_* values from hardware/hwcomposer2.h.
enum class IrisPowerMode : int32_t {
  kOff = 0,
  kDoze = 1,
  kOn = 2,
  kDozeSuspend = 3,
};

struct IrisSessionCallbacks {
  void *cookie = nullptr;
  void (*refresh)(void *cookie) = nullptr;
  // Invoked from an Iris service thread ONLY when SetDsiClkCB(enable=true) arrives.
  // Host must take the primary display lock and call Iris7Controller::OnDsiClkEnabled().
  bool (*on_dsi_clk_enable)(void *cookie) = nullptr;
};

struct IrisDisplayHost {
  void *cookie = nullptr;
  void (*refresh)(void *cookie) = nullptr;
  bool (*get_supported_dsi_clks)(void *cookie, uint64_t *rates, size_t max_rates,
                                 size_t *out_count) = nullptr;
  bool (*set_dynamic_dsi_clk)(void *cookie, uint64_t clk_hz, int *out_err) = nullptr;
};

struct IrisPresentInfo {
  uint64_t display_id = 0;
  sdm::LayerStack *layer_stack = nullptr;
  int active_config = -1;
  bool pending_config = false;
  bool rr_pending = false;
  bool video_present = false;
  uint32_t video_layer_count = 0;
  float video_coverage = 0.0f;
  bool hdr_content = false;
};

// Runtime hardware check (true only when libpwirishalwrapper returns a live wrapper).
bool IsIris7Available();

// Primary display init + Iris service callback registration.
void InitPrimaryDisplay(int32_t vsync_period_ns, uint32_t width, uint32_t height,
                        sdm::DisplayConfigVariableInfo *config,
                        const IrisSessionCallbacks &cb);

// Notify Iris when a display config change has been applied to SDM.
void OnActiveConfigApplied(uint32_t config, sdm::DisplayConfigVariableInfo *info);

// Primary display layer identity & property forwarding.
void OnLayerCreated(uint64_t display_id, uint64_t layer_id);
void OnLayerDestroyed(uint64_t display_id, uint64_t layer_id, bool layer_set_empty);
void OnLayerZOrder(uint64_t display_id, uint64_t layer_id, uint32_t z);
void OnClientTarget(uint64_t display_id);
void OnLayerBuffer(uint64_t display_id, uint64_t layer_id, const native_handle_t *handle);
void OnLayerCompositionType(uint64_t display_id, uint64_t layer_id, bool is_client);
void OnLayerDisplayFrame(uint64_t display_id, uint64_t layer_id, hwc_rect_t frame);
void OnLayerSourceCrop(uint64_t display_id, uint64_t layer_id, hwc_frect_t crop);
void OnLayerTransform(uint64_t display_id, uint64_t layer_id, int32_t transform);

// Per-display Iris 7/7P state machine (ABYP<->PT, explicit MEMC request engine,
// auto video MEMC, and VRR/config switch hold during FRC unwind).
class Iris7Controller {
 public:
  Iris7Controller() = default;
  ~Iris7Controller();
  Iris7Controller(const Iris7Controller &) = delete;
  Iris7Controller &operator=(const Iris7Controller &) = delete;

  void SetHost(const IrisDisplayHost &host);

  void BeforeSetPowerMode(uint64_t display_id, IrisPowerMode mode, bool teardown);
  void AfterSetPowerMode(uint64_t display_id, IrisPowerMode prev_mode, IrisPowerMode mode,
                         bool teardown, bool power_mode_ok);

  void BeforeCommitLayerStack(int &bc0, int &bc1, int &bc2);
  void AfterCommitLayerStack(int bc0, int bc1);
  void OnPostCommitPresent(const IrisPresentInfo &info);

  bool CanApplyPendingConfig();
  bool OnDsiClkEnabled();

  static constexpr int kMemcRequestMaxCmds = 8;
  static constexpr int kMemcRequestMaxVals = 8;
  struct IrisRequestCmd {
    int32_t type = 0;
    int32_t vals[kMemcRequestMaxVals] = {};
    int nvals = 0;
  };

 private:
  enum class DsiClockSetResult : uint8_t {
    kQueued,
    kPanelInactive,
    kDeferred,
    kUnsupported,
    kInvalidTarget,
    kFailed,
  };

  enum class Transition { kProbe, kWake, kSleep };
  struct PowerJob;
  void StartTransition(Transition action);
  void ResetPt();
  void MaybeRequestPt();
  DsiClockSetResult RequestDsiClock(uint64_t clk_hz, int *out_err = nullptr);
  void HandleDsiClockFailure(DsiClockSetResult result, const char *phase);
  bool MaybeRequestExplicitMemc(const IrisPresentInfo &info, const IrisRequestCmd *req_cmds,
                                int req_n);
  void MaybeRequestVideoMemc(const IrisPresentInfo &info, bool video);

  IrisDisplayHost host_ = {};

  // Only the display lock owner advances state. Workers own a single cancellable token.
  std::shared_ptr<PowerJob> job_;
  bool panel_on_ = false;
  bool demand_ = false;
  bool idle_checked_ = false;
  bool abyp_confirmed_ = false;
  // Only failed non-MEMC OFFs survive a request cache replacement.
  struct PqReset {
    unsigned attempts = 0;
    int64_t retry_ns = 0;
  };
  std::map<int32_t, PqReset> pq_resets_;
  void ResetUnusedPq(const IrisRequestCmd *next, int count, const char *reason);
  void RetryPqResets(const IrisRequestCmd *next, int count);
  bool config_hold_ = false;
  int64_t config_retry_ns_ = 0;
  bool SuspendMemcForConfig();
  bool wake_failed_ = false;
  uint32_t wake_attempts_ = 0;
  uint32_t sleep_attempts_ = 0;
  IrisRequestCmd demand_cmds_[kMemcRequestMaxCmds] = {};
  int demand_ncmds_ = 0;

  bool pending_pt_ = false;
  bool pt_confirmed_ = false;
  uint32_t pt_present_count_ = 0;
  uint32_t pt_phase_ = 0;  // 0 request default, 1 settle/request PT, 2 wait PT settle, 4 fire
  uint32_t pt_phase_frame_ = 0;
  uint32_t pt_clock_retries_ = 0;

  static constexpr uint32_t kPtMaxAttempts = 4;
  static constexpr uint32_t kPtLatchFrames = 24;

  // MEMC session state (shared by auto-video and explicit request engine).
  bool memc_on_ = false;
  bool memc_off_pending_ = false;
  bool memc_request_driven_ = false;
  uint32_t memc_video_frames_ = 0;
  uint32_t memc_novideo_frames_ = 0;
  uint32_t memc_request_backoff_ = 0;
  int memc_last_config_ = -1;
  int64_t memc_off_time_ns_ = 0;

  IrisRequestCmd memc_request_cmds_[kMemcRequestMaxCmds] = {};
  int memc_request_ncmds_ = 0;

  static constexpr int64_t kMemcUnwindNs = 200000000;  // 200ms
  static constexpr uint32_t kMemcEnterFrames = 24;
  static constexpr uint32_t kMemcExitFrames = 16;
  static constexpr float kMemcMinVideoCoverage = 0.7f;
};

}  // namespace pxlw_ext
