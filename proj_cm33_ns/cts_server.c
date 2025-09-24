/******************************************************************************
* File Name: cts_server.c
*
* Description: This file contains the Bluetooth LE stack event handler, button
*              interrupt handler and button task. Scanning is started on button
*              press and notifications will be sent to the client when it enabled.
*
* Related Document: See README.md
*
*******************************************************************************
* Copyright 2024-2025, Cypress Semiconductor Corporation (an Infineon company) or
* an affiliate of Cypress Semiconductor Corporation.  All rights reserved.
*
* This software, including source code, documentation and related
* materials ("Software") is owned by Cypress Semiconductor Corporation
* or one of its affiliates ("Cypress") and is protected by and subject to
* worldwide patent protection (United States and foreign),
* United States copyright laws and international treaty provisions.
* Therefore, you may use this Software only as provided in the license
* agreement accompanying the software package from which you
* obtained this Software ("EULA").
* If no EULA applies, Cypress hereby grants you a personal, non-exclusive,
* non-transferable license to copy, modify, and compile the Software
* source code solely for use in connection with Cypress's
* integrated circuit products.  Any reproduction, modification, translation,
* compilation, or representation of this Software except as specified
* above is prohibited without the express written permission of Cypress.
*
* Disclaimer: THIS SOFTWARE IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND,
* EXPRESS OR IMPLIED, INCLUDING, BUT NOT LIMITED TO, NONINFRINGEMENT, IMPLIED
* WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE. Cypress
* reserves the right to make changes to the Software without notice. Cypress
* does not assume any liability arising out of the application or use of the
* Software or any product or circuit described in the Software. Cypress does
* not authorize its products for use in any products where a malfunction or
* failure of the Cypress product may reasonably be expected to result in
* significant property damage, injury or death ("High Risk Product"). By
* including Cypress's product in a High Risk Product, the manufacturer
* of such system or application assumes all risk of such use and in doing
* so agrees to indemnify Cypress against all liability.
*******************************************************************************/

/*******************************************************************************
*Header Files
*******************************************************************************/
#include "wiced_bt_stack.h"
#include "cybsp.h"
#include "retarget_io_init.h"
#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include "cycfg_gatt_db.h"
#include "cycfg_bt_settings.h"
#include "cycfg_gap.h"
#include "wiced_bt_dev.h"
#include "app_bt_utils.h"
#include "cts_server.h"
#include <stdlib.h>
#include "cy_rtc.h"

/*******************************************************************************
* Macros
*******************************************************************************/

/* Date and time on start */
#define RTC_INITIAL_TIME_SEC     (0UL)
#define RTC_INITIAL_TIME_MIN     (0UL)
#define RTC_INITIAL_TIME_HOUR    (0UL)
#define RTC_INITIAL_DATE_DOW     (CY_RTC_DAY_AUTO)
#define RTC_INITIAL_DATE_DOM     (1UL)
#define RTC_INITIAL_DATE_MONTH   (1UL)
#define RTC_INITIAL_DATE_YEAR    (24UL)
#define RTC_HOUR_FORMAT          (CY_RTC_24_HOURS)
#define FIRST_DOW                (1U)
#define LAST_DOW                 (7U)
#define DISCONNECTED_STATE       (0U)
#define DEVICE_CONNECTION_STATUS (0U)
#define EXTRACT_YEAR_LSB         (0xFF)
#define EXTRACT_YEAR_MSB         (8U)
#define CONST_ZERO               (0U)
#define DELAY_10_MS              (10U)
#define DAY_SIZE                 (20U)

#define GPIO_INTERRUPT_PRIORITY  (7U)

/*******************************************************************************
* Variable Definitions
*******************************************************************************/
static uint16_t bt_connection_id = 0;
cy_stc_rtc_config_t initialDateTime = {
    .sec       =  RTC_INITIAL_TIME_SEC,
    .min       =  RTC_INITIAL_TIME_MIN,
    .hour      =  RTC_INITIAL_TIME_HOUR,
    .hrFormat  =  RTC_HOUR_FORMAT,
    .date      =  RTC_INITIAL_DATE_DOM,
    .month     =  RTC_INITIAL_DATE_MONTH,
    .year      =  RTC_INITIAL_DATE_YEAR,
    .dayOfWeek =  RTC_INITIAL_DATE_DOW
};

/* Interrupt config structure */
cy_stc_sysint_t intrCfg =
{
    CYBSP_USER_BTN_IRQ,       /* Interrupt source */
    GPIO_INTERRUPT_PRIORITY   /* Interrupt priority */
};

/*******************************************************************************
* Function Prototypes
*******************************************************************************/
static void           ble_app_init                (void);
static void           ctss_send_notification      (void);
static void           ctss_scan_result_cback      (wiced_bt_ble_scan_results_t *p_scan_result,
        uint8_t *p_adv_data );

/* GATT Event Callback Functions */
static wiced_bt_gatt_status_t ble_app_write_handler(uint16_t conn_id,
        wiced_bt_gatt_opcode_t opcode,
        wiced_bt_gatt_write_req_t *p_data,
        uint16_t *p_error_handle);
static wiced_bt_gatt_status_t ble_app_read_handler(uint16_t conn_id,
        wiced_bt_gatt_opcode_t opcode,
        wiced_bt_gatt_read_t *p_read_data,
        uint16_t len_requested,
        uint16_t *p_error_handle);
static wiced_bt_gatt_status_t ble_app_connect_handler(wiced_bt_gatt_connection_status_t *p_conn_status);
static wiced_bt_gatt_status_t ble_app_server_handler(wiced_bt_gatt_attribute_request_t *p_data, 
        uint16_t *p_error_handle);
static wiced_bt_gatt_status_t ble_app_gatt_event_callback(wiced_bt_gatt_evt_t event,
        wiced_bt_gatt_event_data_t *p_event_data);
static wiced_bt_gatt_status_t app_bt_gatt_req_read_by_type_handler(uint16_t conn_id,
        wiced_bt_gatt_opcode_t opcode,
        wiced_bt_gatt_read_by_type_t *p_read_req,
        uint16_t len_requested,
        uint16_t *p_error_handle);
static void* app_alloc_buffer(int len);
static void app_free_buffer(uint8_t *p_event_data);
gatt_db_lookup_table_t* app_get_attribute(uint16_t handle);

/********************************************************************************
* Function Name: app_bt_management_callback
*********************************************************************************
* Summary:
*   This is a Bluetooth stack event handler function to receive management events from
*   the BLE stack and process as per the application.
*
* Parameters:
*   wiced_bt_management_evt_t event             : BLE event code of one byte length
*   wiced_bt_management_evt_data_t *p_event_data: Pointer to BLE management event
*                                                 structures
*
* Return:
*  wiced_result_t: Error code from WICED_RESULT_LIST or BT_RESULT_LIST
*
*********************************************************************************/
wiced_result_t app_bt_management_callback(wiced_bt_management_evt_t event,
        wiced_bt_management_evt_data_t *p_event_data)
{
    wiced_result_t result = WICED_BT_SUCCESS;
    wiced_bt_device_address_t bda = { 0 };

    switch (event)
    {
    case BTM_ENABLED_EVT:

        /* Bluetooth Controller and Host Stack Enabled */

        if (WICED_BT_SUCCESS == p_event_data->enabled.status)
        {
            /* Bluetooth is enabled */
            wiced_bt_dev_read_local_addr(bda);
            printf("Local Bluetooth Address: ");
            print_bd_address(bda);

            /* Perform application-specific initialization */
            ble_app_init();
        }

        break;

    case BTM_BLE_SCAN_STATE_CHANGED_EVT:

        if(p_event_data->ble_scan_state_changed == BTM_BLE_SCAN_TYPE_HIGH_DUTY)
        {
            printf("Scan State Change: BTM_BLE_SCAN_TYPE_HIGH_DUTY\n");
        }
        else if(p_event_data->ble_scan_state_changed == BTM_BLE_SCAN_TYPE_LOW_DUTY)
        {
            printf("Scan State Change: BTM_BLE_SCAN_TYPE_LOW_DUTY\n");
        }
        else if(p_event_data->ble_scan_state_changed == BTM_BLE_SCAN_TYPE_NONE)
        {
            printf("Scan stopped\n");
        }
        else
        {
            printf("Invalid scan state\n");
        }
        break;

    case BTM_LOCAL_IDENTITY_KEYS_UPDATE_EVT:

        break;

    default:
        printf("Unhandled Bluetooth Management Event: 0x%x %s\n", event,
                get_btm_event_name(event));
        break;
    }
    return result;
}

/*******************************************************************************
* Function Name: ble_app_init
********************************************************************************
* Summary:
*   This function handles application level initialization tasks and is called
*   from the BT management callback once the BLE stack enabled event
*   (BTM_ENABLED_EVT) is triggered. This function is executed in the
*   BTM_ENABLED_EVT management callback.
*
* Parameters:
*   None
*
* Return:
*  None
*
*******************************************************************************/
static void ble_app_init(void)
{
    cy_rslt_t              cy_result = CY_RSLT_SUCCESS;
    wiced_bt_gatt_status_t status    = WICED_BT_GATT_ERROR;

    Cy_GPIO_ClearInterrupt(CYBSP_USER_BTN_PORT, CYBSP_USER_BTN_PIN);
    Cy_GPIO_ClearInterrupt(CYBSP_USER_BTN2_PORT, CYBSP_USER_BTN2_PIN);
    NVIC_ClearPendingIRQ(CYBSP_USER_BTN1_IRQ);

    /* Initialize the interrupt and register interrupt callback */
    Cy_SysInt_Init(&intrCfg, &button_interrupt_handler);
    /* Enable the interrupt in the NVIC */
    NVIC_EnableIRQ(intrCfg.intrSrc);

    /* Initialize RTC */
    cy_result= Cy_RTC_Init(&initialDateTime);
    
    if(CY_RSLT_SUCCESS != cy_result)
    {
        printf("[Error] : RTC Initialization failed!! ");
        handle_app_error();
    }

    /* Disable pairing for this application */
    wiced_bt_set_pairable_mode(WICED_FALSE, DEVICE_CONNECTION_STATUS);

    /* Register with BT stack to receive GATT callback */
    status = wiced_bt_gatt_register(ble_app_gatt_event_callback );
    printf("GATT event Handler registration status: %s \n",
            get_bt_gatt_status_name(status));

    /* Initialize GATT Database */
    status = wiced_bt_gatt_db_init(gatt_database, gatt_database_len, NULL);
    printf("GATT database initialization status: %s \n",
            get_bt_gatt_status_name(status));

    printf("Press User button to start scanning.....\n");
}

/********************************************************************************
* Function Name: void ctss_scan_result_cback
*********************************************************************************
* Summary:
*   This function is registered as a callback to handle the scan results.
*   When the desired device is found, it will try to establish connection with
*   that device.
*
* Parameters:
*   wiced_bt_ble_scan_results_t *p_scan_result: Details of the new device found.
*   uint8_t                     *p_adv_data      : Advertisement data.
*
* Return:
*   None
*
*********************************************************************************/
void ctss_scan_result_cback(wiced_bt_ble_scan_results_t *p_scan_result,
        uint8_t *p_adv_data )
{
    wiced_result_t         result = WICED_BT_SUCCESS;
    uint8_t                length = 0u;
    uint8_t                *adv_name;
    uint8_t                client_device_name[15] = {'C','T','S',' ','C','l',
            'i','e','n','t','\0'};

    if (p_scan_result)
    {
        adv_name = wiced_bt_ble_check_advertising_data(p_adv_data,
                BTM_BLE_ADVERT_TYPE_NAME_COMPLETE,
                &length);
        if(NULL != adv_name)
        {
            /* Check if the peer device's name is "BLE CTS Client" */
            if(CONST_ZERO == memcmp(adv_name, client_device_name, strlen((const char *)client_device_name)))
            {
                printf("\nFound the peer device! BD Addr: ");
                print_bd_address(p_scan_result->remote_bd_addr);

                /* Device found. Stop scan. */
                if(WICED_BT_SUCCESS !=(result = wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_NONE, WICED_TRUE,
                        ctss_scan_result_cback)))
                {
                    printf("\r\nscan off status %d\n", result);
                }
                else
                {
                    printf("Scan completed\n\n");
                }

                printf("Initiating connection\n");
                
                /* Initiate the connection */
                if(wiced_bt_gatt_le_connect(p_scan_result->remote_bd_addr,
                        p_scan_result->ble_addr_type,
                        BLE_CONN_MODE_HIGH_DUTY,
                        WICED_TRUE)!= WICED_TRUE)
                {
                    printf("\rwiced_bt_gatt_connect failed\n");
                }
            }
            else
            {
                printf("BD Addr: ");
                print_bd_address(p_scan_result->remote_bd_addr);
            }
        }
    }
}

/********************************************************************************
* Function Name: ble_app_gatt_event_callback
*********************************************************************************
* Summary:
*   This function handles GATT events from the BT stack.
*
* Parameters:
*   wiced_bt_gatt_evt_t event                   : BLE GATT event code of one byte length
*   wiced_bt_gatt_event_data_t *p_event_data    : Pointer to BLE GATT event structures
*
* Return:
*  wiced_bt_gatt_status_t: See possible status codes in wiced_bt_gatt_status_e
*                          in wiced_bt_gatt.h
*
*********************************************************************************/
static wiced_bt_gatt_status_t ble_app_gatt_event_callback (wiced_bt_gatt_evt_t event,
        wiced_bt_gatt_event_data_t *p_event_data)
{
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_SUCCESS;

    uint16_t error_handle = 0;
    wiced_bt_gatt_attribute_request_t *p_attr_req = &p_event_data->attribute_request;

    /* Call the appropriate callback function based on the GATT event type,
       and pass the relevant event
     * parameters to the callback function */

    switch ( event )
    {
    case GATT_CONNECTION_STATUS_EVT:
        gatt_status = ble_app_connect_handler(&p_event_data->connection_status);
        break;

    case GATT_ATTRIBUTE_REQUEST_EVT:
        gatt_status = ble_app_server_handler(&p_event_data->attribute_request,
                &error_handle);
        if(gatt_status != WICED_BT_GATT_SUCCESS)
        {
            wiced_bt_gatt_server_send_error_rsp(p_attr_req->conn_id,
                    p_attr_req->opcode,
                    error_handle,
                    gatt_status);
        }

        break;

    default:
        gatt_status = WICED_BT_GATT_ERROR;
        break;
    }

    return gatt_status;
}

/********************************************************************************
* Function Name: ble_app_write_handler
*********************************************************************************
* Summary:
*   This function handles Write Requests received from the client device
*
* Parameters:
*  uint16_t conn_id: Connection ID
*  wiced_bt_gatt_opcode_t opcode: GATT opcode
*  wiced_bt_gatt_write_t * p_data: Write data structure
*  uint16_t *p_error_handle: Error handler
*
* Return:
*  wiced_bt_gatt_status_t: See possible status codes in wiced_bt_gatt_status_e
*                          in wiced_bt_gatt.h
*
*********************************************************************************/
static wiced_bt_gatt_status_t ble_app_write_handler(uint16_t conn_id,
        wiced_bt_gatt_opcode_t opcode,
        wiced_bt_gatt_write_req_t *p_data,
        uint16_t *p_error_handle)
{
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_INVALID_HANDLE;
    int i = 0;
    wiced_bool_t isHandleInTable = WICED_FALSE;
    wiced_bool_t validLen = WICED_FALSE;

    *p_error_handle = p_data->handle;

    /* Check for a matching handle entry */
    for(i = 0; i < app_gatt_db_ext_attr_tbl_size; i++)
    {
        if(app_gatt_db_ext_attr_tbl[i].handle == p_data->handle)
        {
            /* Detected a matching handle in external lookup table */
            isHandleInTable = WICED_TRUE;

            /* Check if the buffer has space to store the data */
            validLen = (app_gatt_db_ext_attr_tbl[i].max_len >= p_data->val_len);

            if(validLen)
            {
                /* Value fits within the supplied buffer; copy over the value */
                app_gatt_db_ext_attr_tbl[i].cur_len = p_data->val_len;
                memcpy(app_gatt_db_ext_attr_tbl[i].p_data, p_data->p_val,
                        p_data->val_len);
                gatt_status = WICED_BT_GATT_SUCCESS;
            }
            else
            {
                /* Value to write does not meet size constraints */
                gatt_status = WICED_BT_GATT_INVALID_ATTR_LEN;
            }
            break;
        }
    }

    if (!isHandleInTable)
    {
        /* The write operation was not performed for the indicated handle */
        printf("Write Request to Invalid Handle: 0x%x\n", p_data->handle);
        gatt_status = WICED_BT_GATT_INVALID_HANDLE;
    }

    return gatt_status;
}

/*******************************************************************************
* Function Name: ble_app_read_handler
********************************************************************************
* Summary:
*   This function handles Read Requests received from the client device
*
* Parameters:
*  uint16_t conn_id: Connection ID
*  wiced_bt_gatt_opcode_t opcode: GATT opcode
*  wiced_bt_gatt_read_t * p_read_data: Read data structure
*  uint16_t len_requested: Length requested
*  uint16_t *p_error_handle: Error handler
*
* Return:
*  wiced_bt_gatt_status_t: See possible status codes in wiced_bt_gatt_status_e
*                          in wiced_bt_gatt.h
*
*********************************************************************************/
static wiced_bt_gatt_status_t ble_app_read_handler( uint16_t conn_id,
        wiced_bt_gatt_opcode_t opcode,
        wiced_bt_gatt_read_t *p_read_data,
        uint16_t len_requested,
        uint16_t *p_error_handle)
{
    int to_send;
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_INVALID_HANDLE;
    gatt_db_lookup_table_t *puAttribute;
    int attr_len_to_copy;

    *p_error_handle = p_read_data->handle;

    /* Get the right address for the handle in GATT DB */
    if (NULL != (puAttribute = app_get_attribute(p_read_data->handle)))
    {
        attr_len_to_copy = puAttribute->cur_len;

        printf("GATT Read handler: handle:0x%X, len:%d\n",
                p_read_data->handle, attr_len_to_copy);

        /* If the incoming offset is greater than the current length in the GATT DB
        then the data cannot be read back*/
        if (p_read_data->offset >= puAttribute->cur_len)
        {
            to_send = MIN(len_requested, attr_len_to_copy - p_read_data->offset);

            uint8_t *from = ((uint8_t *)puAttribute->p_data) + p_read_data->offset;

            gatt_status = wiced_bt_gatt_server_send_read_handle_rsp(conn_id, opcode, to_send, from, NULL);
        }
        else
        {
            gatt_status = WICED_BT_GATT_INVALID_OFFSET;
        }
    }

    return gatt_status;
}

/*******************************************************************************
* Function Name: app_gatt_read_by_type_handler
********************************************************************************
* Summary:
* This function handles the GATT read by type request events from the stack
*
* Parameters:
*  uint16_t conn_id: Connection ID
*  wiced_bt_gatt_opcode_t opcode: GATT opcode
*  wiced_bt_gatt_read_by_type_t * p_read_data: Read data structure
*  uint16_t len_requested: Length requested
*  uint16_t *p_error_handle: Error handler
*
* Return:
*  wiced_bt_gatt_status_t: GATT result
*
*******************************************************************************/
static wiced_bt_gatt_status_t app_bt_gatt_req_read_by_type_handler(uint16_t conn_id,
        wiced_bt_gatt_opcode_t opcode,
        wiced_bt_gatt_read_by_type_t *p_read_req,
        uint16_t len_requested,
        uint16_t *p_error_handle)
{
    gatt_db_lookup_table_t *puAttribute;
    wiced_bt_gatt_status_t gatt_status;
    uint16_t last_handle = 0;
    uint16_t attr_handle = p_read_req->s_handle;
    uint8_t *p_rsp = app_alloc_buffer(len_requested);
    uint8_t pair_len = 0;
    int used = 0;

    if (NULL == p_rsp)
    {
        printf("No memory, len_requested: %d!!\r\n",len_requested);
        gatt_status =  WICED_BT_GATT_INSUF_RESOURCE;
    }
    else
    {
        /* Read by type returns all attributes of the specified type, between the
           start and end handles */
        while (WICED_TRUE)
        {
            *p_error_handle = attr_handle;
            last_handle = attr_handle;
            attr_handle = wiced_bt_gatt_find_handle_by_type(attr_handle,
                    p_read_req->e_handle,
                    &p_read_req->uuid);
                    
            if (CONST_ZERO == attr_handle)
            {
                break;
            }

            if ((puAttribute = app_get_attribute(attr_handle)) == NULL)
            {
                printf("found type but no attribute for %d \r\n",last_handle);
                app_free_buffer(p_rsp);
                gatt_status = WICED_BT_GATT_INVALID_HANDLE;
                break;
            }

            int filled = wiced_bt_gatt_put_read_by_type_rsp_in_stream(p_rsp + used,
                    len_requested - used,
                    &pair_len,
                    attr_handle,
                    puAttribute->cur_len,
                    puAttribute->p_data);
                    
            if (CONST_ZERO == filled)
            {
                break;
            }
            
            used += filled;

            /* Increment starting handle for next search to one past current */
            attr_handle++;
        }

        if(CONST_ZERO == used)
        {
            printf("attr not found  start_handle: 0x%04x, end_handle: 0x%04x,"
                    " Type: 0x%04x\r\n",
                    p_read_req->s_handle,
                    p_read_req->e_handle,
                    p_read_req->uuid.uu.uuid16);

            app_free_buffer(p_rsp);
            gatt_status = WICED_BT_GATT_INVALID_HANDLE;
        }
        else
        {

            /* Send the response */
            gatt_status = wiced_bt_gatt_server_send_read_by_type_rsp(conn_id,
                    opcode,
                    pair_len,
                    used,
                    p_rsp,
                    (void *)app_free_buffer);
        }
    }
    
    if(WICED_BT_SUCCESS != gatt_status)
    {
        app_free_buffer(p_rsp);
    }

    return gatt_status;
}

/*******************************************************************************
* Function Name: ble_app_connect_handler
*********************************************************************************
* Summary:
*   This callback function handles connection status changes.
*
* Parameters:
*   wiced_bt_gatt_connection_status_t *p_conn_status  : Pointer to data that has
*                                                       connection details
*
* Return:
*  wiced_bt_gatt_status_t: See possible status codes in wiced_bt_gatt_status_e
*                                in wiced_bt_gatt.h
*
*********************************************************************************/
static wiced_bt_gatt_status_t ble_app_connect_handler (wiced_bt_gatt_connection_status_t *p_conn_status)
{
    wiced_bt_gatt_status_t status = WICED_BT_GATT_SUCCESS;
    wiced_result_t result;

    if ( NULL != p_conn_status )
    {
        if ( p_conn_status->connected )
        {
            /* Device has connected */
            printf("Connected : BD Addr: " );
            print_bd_address(p_conn_status->bd_addr);
            printf("Connection ID '%d'\n", p_conn_status->conn_id);

            /* Store the connection ID */
            bt_connection_id = p_conn_status->conn_id;

        }
        else
        {
            /* Device has disconnected */
            printf("\nDisconnected : BD Addr: " );
            print_bd_address(p_conn_status->bd_addr);
            printf("Connection ID '%d', Reason '%s'\n", p_conn_status->conn_id,
                    get_bt_gatt_disconn_reason_name(p_conn_status->reason));

            /* Set the connection id to zero to indicate disconnected state */
            bt_connection_id = DISCONNECTED_STATE;

            /*restart the scan*/
            result = wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_HIGH_DUTY,
                    WICED_TRUE,
                    ctss_scan_result_cback);
            if(WICED_BT_PENDING != result)
            {
                printf("Cannot restart scanning. Error: %d \n", result);
            }
            else
            {
                printf("\r\nScanning.....\n");
            }

        }

        status = WICED_BT_GATT_ERROR ;
    }

    return status;
}

/********************************************************************************
* Function Name: ble_app_server_handler
*********************************************************************************
* Summary:
*   This function handles GATT server events from the BT stack.
*
* Parameters:
*  wiced_bt_gatt_attribute_request_t *p_data: GATT request data structure
*  uint16_t *p_error_handle: Error handler
*
* Return:
*  wiced_bt_gatt_status_t: See possible status codes in wiced_bt_gatt_status_e
*                          in wiced_bt_gatt.h
*
*********************************************************************************/
static wiced_bt_gatt_status_t ble_app_server_handler (wiced_bt_gatt_attribute_request_t *p_data, uint16_t *p_error_handle)
{
    wiced_bt_gatt_status_t status = WICED_BT_GATT_SUCCESS;
    wiced_bt_gatt_write_req_t *p_write_request = &p_data->data.write_req;

    switch ( p_data->opcode )
    {
    case GATT_REQ_READ:
    case GATT_REQ_READ_BLOB:
        /* Attribute read request */
        status = ble_app_read_handler(p_data->conn_id, p_data->opcode,
                &p_data->data.read_req,
                p_data->len_requested, p_error_handle);
        break;
    case GATT_REQ_READ_BY_TYPE:
        status = app_bt_gatt_req_read_by_type_handler(p_data->conn_id,
                p_data->opcode,
                &p_data->data.read_by_type,
                p_data->len_requested, p_error_handle);
        break;
        /* Attribute write request */
    case GATT_REQ_WRITE:
    case GATT_CMD_WRITE:
        status = ble_app_write_handler(p_data->conn_id,
                p_data->opcode,
                &(p_data->data.write_req), p_error_handle);
        if((p_data->opcode == GATT_REQ_WRITE) && (status == WICED_BT_GATT_SUCCESS))
        {
            wiced_bt_gatt_server_send_write_rsp(p_data->conn_id,
                    p_data->opcode,
                    p_write_request->handle);
            if(app_cts_current_time_client_char_config[0])
            {
                ctss_send_notification();
            }
        }
        break;

    default:
        status = WICED_BT_GATT_ERROR;
    }
    return status;
}

/*********************************************************************
* Function Name: static void ctss_send_notification
**********************************************************************
* Summary:
*   Send GATT notification every millisecond.
*
* Parameters:
*   None
*
* Return:
*   None
*
**********************************************************************/
static void ctss_send_notification(void)
{
    /* Variable used for storing date and time */
    cy_stc_rtc_config_t date_time;

    int year, month, day, hour, minute, second, dayOfWeek;
    char dayName[DAY_SIZE];

    wiced_bt_gatt_status_t status = WICED_BT_GATT_SUCCESS;

    /* Get the current date and time */
    Cy_RTC_GetDateAndTime(&date_time);

    date_time.year += TM_YEAR_BASE;
    app_cts_current_time[0]= (uint8_t) (date_time.year & EXTRACT_YEAR_LSB);
    app_cts_current_time[1]= (uint8_t) ((date_time.year) >> EXTRACT_YEAR_MSB);
    app_cts_current_time[2] = date_time.month;
    app_cts_current_time[3] = date_time.date;
    app_cts_current_time[4] = date_time.hour;
    app_cts_current_time[5] = date_time.min;
    app_cts_current_time[6] = date_time.sec;
    app_cts_current_time[7] = date_time.dayOfWeek;
    app_cts_current_time[8] = CONST_ZERO;
    app_cts_current_time[9] = CONST_ZERO;

    status = wiced_bt_gatt_server_send_notification(bt_connection_id,
            HDLC_CTS_CURRENT_TIME_VALUE,
            app_cts_current_time_len,
            app_cts_current_time,NULL);

    year = (app_cts_current_time[1] << EXTRACT_YEAR_MSB) | app_cts_current_time[0];
    month = app_cts_current_time[2];
    day = app_cts_current_time[3];
    hour = app_cts_current_time[4];
    minute = app_cts_current_time[5];
    second = app_cts_current_time[6];
    dayOfWeek = app_cts_current_time[7];

    switch (dayOfWeek) {
    case 1:
        strcpy(dayName, "Sunday");
        break;
    case 2:
        strcpy(dayName, "Monday");
        break;
    case 3:
        strcpy(dayName, "Tuesday");
        break;
    case 4:
        strcpy(dayName, "Wednesday");
        break;
    case 5:
        strcpy(dayName, "Thursday");
        break;
    case 6:
        strcpy(dayName, "Friday");
        break;
    case 7:
        strcpy(dayName, "Saturday");
        break;
    default:
        strcpy(dayName, "Invalid day");
    }
    printf("Date (dd-mm-yyyy): %d - %d - %d\nTime (HH:MM:SS): %d : %d : %d\nDayOfWeek = %s\n", day, month, year, hour, minute, second, dayName );

    if (WICED_BT_GATT_SUCCESS != status)
    {
        printf("Send notification failed\n");
    }
}

/*******************************************************************************
* Function Name: button_interrupt_handler
********************************************************************************
*
* Summary:
*   This interrupt handler enables or disables GATT notifications upon button
*   press.
*
* Parameters:
*  void
*
* Return:
*   void
*
*******************************************************************************/
void button_interrupt_handler(void)
{
    /* Clear the interrupt */
    Cy_GPIO_ClearInterrupt(CYBSP_USER_BTN_PORT, CYBSP_USER_BTN_PIN);

    BaseType_t xHigherPriorityTaskWoken;
    xHigherPriorityTaskWoken = pdFALSE;
    vTaskNotifyGiveFromISR(button_task_handle, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR( xHigherPriorityTaskWoken );

}

/*******************************************************************************
* Function Name: button_task
********************************************************************************
*
* Summary:
*   This task enables or disables notifications from the server upon button press.
*
* Parameters:
*   void *pvParameters:                Not used
*
* Return:
*   None
*
*******************************************************************************/
void button_task(void *pvParameters)
{
    wiced_result_t result;
    
    for(;;)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        result = wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_HIGH_DUTY, WICED_TRUE,
                ctss_scan_result_cback);
                
        if ((WICED_BT_PENDING == result) || (WICED_BT_BUSY == result))
        {
            printf("\r\nScanning.....\n");
        }
        else
        {
            printf("\rError: Starting scan failed. Error code: %d\n", result);
            break;
        }
    }
}

/*******************************************************************************
* Function Name: app_get_attribute
********************************************************************************
* Summary:
* This function searches through the GATT DB to point to the attribute
* corresponding to the given handle
*
* Parameters:
*  uint16_t handle: Handle to search for in the GATT DB
*
* Return:
*  gatt_db_lookup_table_t *: Pointer to the correct attribute in the GATT DB
*
*******************************************************************************/
gatt_db_lookup_table_t *app_get_attribute(uint16_t handle)
{
    /* Search for the given handle in the GATT DB and return the pointer to the
    correct attribute */
    uint8_t array_index = 0;
    gatt_db_lookup_table_t *status = NULL;

    for (array_index = 0; array_index < app_gatt_db_ext_attr_tbl_size; array_index++)
    {
        if (app_gatt_db_ext_attr_tbl[array_index].handle == handle)
        {
            status = &app_gatt_db_ext_attr_tbl[array_index];
            break;
        }
    }
    
    return status;
}

/*******************************************************************************
* Function Name: app_free_buffer
*******************************************************************************
* Summary:
*  This function frees up the memory buffer
*
*
* Parameters:
*  uint8_t *p_data: Pointer to the buffer to be free
*
******************************************************************************/
static void app_free_buffer(uint8_t *p_buf)
{
    vPortFree(p_buf);
}

/*******************************************************************************
* Function Name: app_alloc_buffer
*******************************************************************************
* Summary:
*  This function allocates a memory buffer.
*
*
* Parameters:
*  int len: Length to allocate
*
******************************************************************************/
static void* app_alloc_buffer(int len)
{
    return pvPortMalloc(len);
}
/* [] END OF FILE */
