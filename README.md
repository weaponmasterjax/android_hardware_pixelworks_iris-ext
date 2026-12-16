# Pixelworks Iris 7/7P HWC Extension (`libpxlw_iris_ext`)

Standalone vendor extension library encapsulating the Pixelworks Iris 7/7P HWC state machine and `libpwirishalwrapper.so` / `IIris@1.0` HIDL bridge, keeping `hardware/qcom-caf/*/display` down to a minimal hook layer.

## Features

- **ABYP → PT State Machine**: Post-wake dynamic DSI bit-clock arming, bounce/latch, and `irisConfigureSet(56, 0)` transition with AOD `Doze → On` skip when PT is already confirmed.
- **Explicit Iris Request Engine**: Parses `sys.display.iris.memc_request` (`type:v0,v1,...;...` multi-command or legacy type-258 payload) and applies `irisConfigureSet(type, ...)` at the `Present` boundary with timing interlocks and retry backoff.
- **Auto Video MEMC**: SDR-only single fullscreen video layer detection (`>= 70%` framebuffer coverage, gated by `persist.sys.display.iris.auto_memc`) with hysteresis and sticky OFF retry.
- **FRC Unwind VRR Hold**: Holds SF refresh-rate / config switches while MEMC is active or unwinding (`200ms` grace) to prevent `MEMC_CTRL_SWITCH_TIMEOUT`.
- **Runtime Soft-Iris Safety**: All operations check `PxlwIrisWrapper::GetInstance()` at runtime so soft-iris devices sharing `pxlw_hw_iris7` are unaffected.

## Build & Integration

1. Register this namespace in device `PRODUCT_SOONG_NAMESPACES`:
   ```makefile
   PRODUCT_SOONG_NAMESPACES += hardware/pixelworks/iris-ext
   ```
2. Set the Soong variables in the device makefile:
   ```makefile
   $(call soong_config_set,qtidisplay,pxlw_vendor_namespace,<vendor_ns>)
   $(call soong_config_set_bool,qtidisplay,pxlw_hw_iris7,true)
   ```
3. Link `//hardware/pixelworks/iris-ext:libpxlw_iris_ext` in the display composer when both `(pxlw_vendor_namespace, pxlw_hw_iris7)` are active.

## Properties

- `sys.display.iris.memc_request`: Explicit `irisConfigureSet` request payload (`"258:40,-1,34,-1,3,60;267:3,17;273:1,3"`, legacy `"10,-1,50,-1,0,60"`, or `"off"` / `"0"`).
- `persist.sys.display.iris.auto_memc`: Auto video MEMC master switch (`0` = off, default `1`).
- `ro.vendor.display.iris.pt_bit_clk` / `ro.vendor.display.iris.default_bit_clk` (optional): Override dynamic DSI bit-clock rates (Hz) instead of querying `GetSupportedDSIClock()`.
