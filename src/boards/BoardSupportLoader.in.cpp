
#cmakedefine01 LIMESUITENG_USB_FX3
#cmakedefine01 LIMESUITENG_USB_FTDI
#cmakedefine01 LIMESUITENG_PCIE
#cmakedefine01 LIMESUITENG_shiva

// Board specific factories identify their boards by IDs that the system exposes without communicating with the
// device (PCI or USB vendor and product IDs). The probing factories take the devices whose IDs several boards
// share, and ask them which board they are.
void __loadLimeSDR();
void __loadFTDI();
void __loadLimeSDR_XTRX();
void __loadLimeSDR_X3();
void __loadLimeSDR_MMX8();
void __loadsSDR();
void __loadLimeSDR_Micro();
void __loadDeviceFactoryLitePCIe();
void __loadDeviceFactoryLA9310();
void __loadDeviceFactoryPCIe_shiva();
void __loadLimeRFE();
void __loadLimeRFE_8001P();
void __loadDeviceFactoryLimeRFESerial();

void __loadBoardSupport()
{
#if LIMESUITENG_USB_FX3
    __loadLimeSDR();
#endif

#if LIMESUITENG_USB_FTDI
    __loadFTDI();
#endif

#if LIMESUITENG_PCIE
    __loadLimeSDR_XTRX();
    __loadLimeSDR_X3();
    __loadLimeSDR_MMX8();
    __loadsSDR();
    __loadLimeSDR_Micro();
    __loadDeviceFactoryLitePCIe();
    __loadDeviceFactoryLA9310();
#endif

    // LimeRFE family boards on USB serial ports, by their USB IDs, and other serial ports by probing
    __loadLimeRFE();
    __loadLimeRFE_8001P();
    __loadDeviceFactoryLimeRFESerial();
}
