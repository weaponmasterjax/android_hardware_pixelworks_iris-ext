/*
 * SPDX-FileCopyrightText: 2025-2026 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * Private symbol declarations for vendor libpwirishalwrapper.so (Iris 7/7P).
 * Signatures must stay aligned with: nm -D libpwirishalwrapper.so | c++filt
 */

#pragma once

#include <cutils/native_handle.h>
#include <hardware/hwcomposer_defs.h>

namespace sdm {
struct DisplayConfigVariableInfo;
struct LayerStack;
}  // namespace sdm

namespace pxlw {

class PxlwIrisWrapper {
 public:
  static PxlwIrisWrapper *GetInstance();

  void SetRefreshCB(void (*cb)(void *), void *cookie);
  void SetDsiClkCB(bool (*cb)(void *, bool), void *cookie);
  void SetPanelOscStateCB(bool (*cb)(void *, bool), void *cookie);
  void SetApColorModeCB(void (*cb)(void *, bool), void *cookie);

 private:
  PxlwIrisWrapper() = default;
};

class PxlwIris7Wrapper {
 public:
  PxlwIris7Wrapper();
  virtual ~PxlwIris7Wrapper();

  int InitPrimaryDisplay(int vsync_period_ns, unsigned int width, unsigned int height);

  void BeforeSetPowerMode(unsigned long display, int mode, bool from_event);
  void AfterSetPowerMode(unsigned long display, int mode, bool from_event);

  void SetActiveConfig(int display_type, int display_id, sdm::DisplayConfigVariableInfo *info);
  void SetActiveConfig(int display_type, int display_id, unsigned int config_index,
                       sdm::DisplayConfigVariableInfo *info);

  void PresentDisplay(unsigned long display);

  // Writes span out[0..1] (8 bytes); a branch may rewrite out[0].
  int BuildLayerStack(int a, int b, sdm::LayerStack *stack, int *out);
  void Present(int a, int b, bool &flag, sdm::LayerStack *stack);
  void BeforeCommitLayerStack(int a, int b, int &x, int &y, int &z);
  void AfterCommitLayerStack(int a, int b, int x, int y);

  void CreateLayer(unsigned long display, unsigned long layer_id);
  void DestroyLayer(unsigned long display, unsigned long layer_id);
  void SetLayerBuffer(unsigned long display, unsigned long layer_id,
                      const native_handle_t *handle, int acquire_fence);
  void SetLayerZOrder(unsigned long display, unsigned long layer_id, unsigned int z);
  void SetLayerDisplayFrame(unsigned long display, unsigned long layer_id, hwc_rect frame);
  void SetLayerSourceCrop(unsigned long display, unsigned long layer_id, hwc_rect crop);
  void SetLayerTransform(unsigned long display, unsigned long layer_id, int transform);
  void SetLayerCompositionType(unsigned long display, unsigned long layer_id, int type);
  void SetLayerSetEmpty(int display_type, int display_id, bool empty);
  void SetClientTarget(unsigned long display, int acquire_fence);

 private:
  friend class PxlwIrisWrapper;
};

inline PxlwIris7Wrapper *AsIris7Wrapper(PxlwIrisWrapper *w) {
  return w ? reinterpret_cast<PxlwIris7Wrapper *>(w) : nullptr;
}

}  // namespace pxlw
