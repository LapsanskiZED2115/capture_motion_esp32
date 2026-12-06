#include "device_mac.h"
#include <stdio.h>
#include "esp_mac.h"

void device_mac_print(void)
{
    uint8_t bluetooth_mac_address[6];

    esp_read_mac(bluetooth_mac_address, ESP_MAC_BT);

    printf("MAC Bluetooth:       %02X:%02X:%02X:%02X:%02X:%02X\n",
           bluetooth_mac_address[0], bluetooth_mac_address[1], bluetooth_mac_address[2],
           bluetooth_mac_address[3], bluetooth_mac_address[4], bluetooth_mac_address[5]);
}