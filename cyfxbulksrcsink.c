/*
 ============================================================================
 *
 * Project: FX3_ADC_Capture
 *
 * Description:
 * This firmware uses the FX3's GPIF II interface to capture data from a
 * high-speed ADC. Upon an external trigger, it captures a fixed amount of
 * data and transfers it to the PC over a USB 3.0 Bulk IN endpoint.
 * This project is based on the Cypress Bulk Loop example for stability.
 *
 * ============================================================================
 */

#include "cyfxbulksrcsink.h"
#include "cyu3types.h"
#include "cyfx3_api.h"
#include "cyu3pib.h"
#include "cyu3dma.h"
#include "cyu3usb.h"
#include "cyu3error.h"
#include "cyu3uart.h"
#include "cyu3os.h"
#include "cyu3system.h"
#include "cyu3gpif.h"
#include "cyfxgpif2config.h" // <-- GPIF II Designer로 생성한 헤더 파일

/* Constants */
#define CY_FX_APP_THREAD_STACK          (0x1000)    /* 4 KB */
#define CY_FX_APP_THREAD_PRIORITY       (8)

/* DMA Channel parameters */
#define CY_FX_DMA_BUF_SIZE              (4096)      /* 4 KB 버퍼 크기 */
#define CY_FX_DMA_BUF_COUNT             (4)         /* DMA 버퍼 개수 */

/* Endpoint and Socket definitions */
#define CY_FX_EP_PRODUCER_GPIF_SOCKET   CY_U3P_PIB_SOCKET_0
#define CY_FX_EP_CONSUMER_USB_SOCKET    CY_U3P_UIB_SOCKET_CONS_1  /* USB EP1 IN이 소비자 */
#define CY_FX_EP_PRODUCER_USB           (0x81)      /* EP 1 IN */
/* Global Variables */
static CyU3PThread      g_appThread;                /* Application thread structure */
static CyU3PDmaChannel  g_dmaChannel;               /* DMA channel handle */
static CyBool_t         g_isApplicationActive = CyFalse;  /* Application active flag */

/* Application Error Handler */
void
CyFxAppErrorHandler (
        CyU3PReturnStatus_t apiRetStatus)
{
    CyU3PDebugPrint (4, "Application Error Handler Called, Error Code = %d\n", apiRetStatus);
    /* In case of a fatal error, hang here */
    for (;;)
    {
        CyU3PThreadSleep (100);
    }
}

/* UART for Debugging */
void
CyFxAppDebugInit (void)
{
    CyU3PUartConfig_t uartConfig;
    CyU3PReturnStatus_t apiRetStatus;

    apiRetStatus = CyU3PUartInit();
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyFxAppErrorHandler(apiRetStatus);
    }

    CyU3PMemSet ((uint8_t *)&uartConfig, 0, sizeof (uartConfig));
    uartConfig.baudRate = CY_U3P_UART_BAUDRATE_115200;
    uartConfig.stopBit = CY_U3P_UART_ONE_STOP_BIT;
    uartConfig.parity = CY_U3P_UART_NO_PARITY;
    uartConfig.txEnable = CyTrue;
    uartConfig.rxEnable = CyFalse;
    uartConfig.flowCtrl = CyFalse;
    uartConfig.isDma = CyTrue;

    apiRetStatus = CyU3PUartSetConfig (&uartConfig, NULL);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyFxAppErrorHandler(apiRetStatus);
    }

    apiRetStatus = CyU3PDebugInit (CY_U3P_LPP_SOCKET_UART_CONS, 8);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyFxAppErrorHandler(apiRetStatus);
    }
    CyU3PDebugPrint (4, "\nDebug Initialized\n");
}

/* This function starts the application */
void
CyFxAppStart (void)
{
    CyU3PEpConfig_t epConfig;
    CyU3PDmaChannelConfig_t dmaConfig;
    CyU3PReturnStatus_t apiRetStatus;

    /* Configure USB EP */
    CyU3PMemSet ((uint8_t *)&epConfig, 0, sizeof(epConfig));
    epConfig.enable = CyTrue;
    epConfig.epType = CY_U3P_USB_EP_BULK;
    epConfig.burstLen = 16;
    epConfig.streams = 0;
    epConfig.pcktSize = 1024;
    epConfig.isoPkts = 0;

    apiRetStatus = CyU3PSetEpConfig(CY_FX_EP_PRODUCER_USB, &epConfig);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyU3PDebugPrint (4, "CyU3PSetEpConfig failed, Error code = %d\n", apiRetStatus);
        CyFxAppErrorHandler (apiRetStatus);
    }

    /* Create a MANUAL_IN DMA channel between GPIF and USB EP */
    CyU3PMemSet((uint8_t *)&dmaConfig, 0, sizeof(dmaConfig));
    dmaConfig.size           = CY_FX_DMA_BUF_SIZE;
    dmaConfig.count          = CY_FX_DMA_BUF_COUNT;
    dmaConfig.prodSckId      = CY_FX_EP_PRODUCER_GPIF_SOCKET;
    dmaConfig.consSckId      = CY_FX_EP_CONSUMER_USB_SOCKET;
    dmaConfig.dmaMode        = CY_U3P_DMA_MODE_BYTE;
    dmaConfig.notification   = 0; /* No notification needed for manual channel */
    dmaConfig.cb             = NULL;
    dmaConfig.prodHeader     = 0;
    dmaConfig.prodFooter     = 0;
    dmaConfig.consHeader     = 0;
    dmaConfig.prodAvailCount = 0;

    apiRetStatus = CyU3PDmaChannelCreate (&g_dmaChannel, CY_U3P_DMA_TYPE_MANUAL_IN, &dmaConfig);
    if (apiRetStatus != CY_U3P_SUCCESS)

    {
        CyU3PDebugPrint (4, "CyU3PDmaChannelCreate failed, Error code = %d\n", apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Set DMA channel transfer size to infinite */
    apiRetStatus = CyU3PDmaChannelSetXfer (&g_dmaChannel, 0);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyU3PDebugPrint (4, "CyU3PDmaChannelSetXfer failed, Error code = %d\n", apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Start the GPIF state machine */
    apiRetStatus = CyU3PGpifSMStart (START, ALPHA_START);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyU3PDebugPrint (4, "CyU3PGpifSMStart failed, Error code = %d\n", apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    g_isApplicationActive = CyTrue;
    CyU3PDebugPrint (4, "Application Started\n");
}

/* This function stops the application */
void
CyFxAppStop (void)
{
    CyU3PEpConfig_t epConfig;
    CyU3PReturnStatus_t apiRetStatus;

    g_isApplicationActive = CyFalse;

    /* Stop and destroy the DMA channel */
    CyU3PDmaChannelDestroy (&g_dmaChannel);

    /* Stop GPIF state machine */
    CyU3PGpifDisable(CyFalse);

    /* Flush and disable the USB endpoint */
    CyU3PUsbFlushEp(CY_FX_EP_PRODUCER_USB);
    CyU3PMemSet ((uint8_t *)&epConfig, 0, sizeof(epConfig));
    epConfig.enable = CyFalse;
    apiRetStatus = CyU3PSetEpConfig(CY_FX_EP_PRODUCER_USB, &epConfig);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyU3PDebugPrint (4, "CyU3PSetEpConfig failed, Error code = %d\n", apiRetStatus);
        CyFxAppErrorHandler (apiRetStatus);
    }
    CyU3PDebugPrint (4, "Application Stopped\n");
}

/* USB Event Callback */
void
CyFxAppUSBEventCB (
    CyU3PUsbEventType_t evtype,
    uint16_t            evdata)
{
    switch (evtype)
    {
        case CY_U3P_USB_EVENT_SETCONF:
            if (g_isApplicationActive)
            {
                CyFxAppStop();
            }
            CyFxAppStart();
            break;

        case CY_U3P_USB_EVENT_RESET:
        case CY_U3P_USB_EVENT_DISCONNECT:
            if (g_isApplicationActive)
            {
                CyFxAppStop();
            }
            break;

        default:
            break;
    }
}

/* Application's main thread entry function */
void
AppThread_Entry (
        uint32_t input)
{
    CyU3PReturnStatus_t apiRetStatus;
    CyU3PDmaBuffer_t dmaBuffer;

    /* Initialize the Debug Module */
    CyFxAppDebugInit();


    /* Load the GPIF configuration */
    apiRetStatus = CyU3PGpifLoad (&CyFxGpifConfig);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyU3PDebugPrint(4, "CyU3PGpifLoad failed, Error code = %d\n", apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Start the USB functionality */
    apiRetStatus = CyU3PUsbStart();
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyU3PDebugPrint(4, "CyU3PUsbStart failed, Error code = %d\n", apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }

    /* Register USB event callbacks */
    CyU3PUsbRegisterEventCallback(CyFxAppUSBEventCB);

    /*
     * The Bulk Loop example has a more complex USB descriptor setup.
     * We let it handle the descriptors. We just need to connect to the host.
     */
    extern const uint8_t CyFxUSB30DeviceDscr[];
    extern const uint8_t CyFxUSB20DeviceDscr[];
    extern const uint8_t CyFxUSBBOSDscr[];
    extern const uint8_t CyFxUSBDeviceQualDscr[];
    extern const uint8_t CyFxUSBSSConfigDscr[];
    extern const uint8_t CyFxUSBHSConfigDscr[];
    extern const uint8_t CyFxUSBStringLangIDDscr[];
    extern const uint8_t CyFxUSBManufactureDscr[];
    extern const uint8_t CyFxUSBProductDscr[];

    CyU3PUsbSetDesc(CY_U3P_USB_SET_SS_DEVICE_DESCR, 0, (uint8_t *)CyFxUSB30DeviceDscr);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_HS_DEVICE_DESCR, 0, (uint8_t *)CyFxUSB20DeviceDscr);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_SS_BOS_DESCR, 0, (uint8_t *)CyFxUSBBOSDscr);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_DEVQUAL_DESCR, 0, (uint8_t *)CyFxUSBDeviceQualDscr);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_SS_CONFIG_DESCR, 0, (uint8_t *)CyFxUSBSSConfigDscr);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_HS_CONFIG_DESCR, 0, (uint8_t *)CyFxUSBHSConfigDscr);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_STRING_DESCR, 0, (uint8_t *)CyFxUSBStringLangIDDscr);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_STRING_DESCR, 1, (uint8_t *)CyFxUSBManufactureDscr);
    CyU3PUsbSetDesc(CY_U3P_USB_SET_STRING_DESCR, 2, (uint8_t *)CyFxUSBProductDscr);

    /* Connect the USB port */
    apiRetStatus = CyU3PConnectState(CyTrue, CyTrue);
    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        CyU3PDebugPrint(4, "CyU3PConnectState failed, Error code = %d\n", apiRetStatus);
        CyFxAppErrorHandler(apiRetStatus);
    }


    /* Main application loop */
    for (;;)
    {
        if (g_isApplicationActive)
        {
            /* Wait for a buffer to be filled by the GPIF state machine */
            apiRetStatus = CyU3PDmaChannelGetBuffer(&g_dmaChannel, &dmaBuffer, CYU3P_WAIT_FOREVER);
            if (apiRetStatus == CY_U3P_SUCCESS)
            {
                /* Got a buffer. Send it to the USB host. */
                apiRetStatus = CyU3PDmaChannelCommitBuffer(&g_dmaChannel, dmaBuffer.count, 0);
                if (apiRetStatus != CY_U3P_SUCCESS)
                {
                    CyU3PDebugPrint(4, "CyU3PDmaChannelCommitBuffer failed, error code = %d\n", apiRetStatus);
                }
            }
            else
            {
                 CyU3PDebugPrint(4, "CyU3PDmaChannelGetBuffer failed, error code = %d\n", apiRetStatus);
            }
        }
        else
        {
            /* Application is not active. Sleep for a while. */
            CyU3PThreadSleep(100);
        }
    }
}


/* Application define function, this is the first component of the application that is called by the RTOS kernel. */
void
CyFxApplicationDefine (
        void)
{
    void *ptr;
    CyU3PReturnStatus_t apiRetStatus;

    /* Allocate the memory for the application thread stack */
    ptr = CyU3PMemAlloc (CY_FX_APP_THREAD_STACK);
    if (ptr == 0)
    {
        /* Error handling */
        while(1);
    }

    /* Create the application thread */
    apiRetStatus = CyU3PThreadCreate (&g_appThread,                  /* App thread structure */
                          "21:ADC_Capture",                /* Thread name */
                          AppThread_Entry,                 /* App thread entry function */
                          0,                               /* No input parameter to thread */
                          ptr,                             /* Pointer to the allocated stack */
                          CY_FX_APP_THREAD_STACK,          /* App thread stack size */
                          CY_FX_APP_THREAD_PRIORITY,       /* App thread priority */
                          CY_FX_APP_THREAD_PRIORITY,       /* App thread pre-emption threshold */
                          CYU3P_NO_TIME_SLICE,             /* No time slice for the application thread */
                          CYU3P_AUTO_START                 /* Start the thread immediately */
                          );

    if (apiRetStatus != CY_U3P_SUCCESS)
    {
        /* Thread creation failed */
        while(1);
    }
}

/* Main function */
int
main (void)
{
    CyU3PIoMatrixConfig_t io_cfg;
    CyU3PReturnStatus_t status;

    /* Initialize the device */
    status = CyU3PDeviceInit (NULL);
    if (status != CY_U3P_SUCCESS)
    {
        goto handle_fatal_error;
    }

    /* Initialize the I/O matrix */
    CyU3PMemSet ((uint8_t *)&io_cfg, 0, sizeof(io_cfg));
    /* The IO matrix configuration is handled by CyU3PGpifLoad() */
    status = CyU3PDeviceConfigureIOMatrix (&io_cfg);
    if (status != CY_U3P_SUCCESS)
    {
        goto handle_fatal_error;
    }

    /* This is a non-returnable call for applications that use the RTOS. */
    CyU3PKernelEntry ();

    return 0;

handle_fatal_error:
    /* Cannot recover from this error. */
    while (1);
}
