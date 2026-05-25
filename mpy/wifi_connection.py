import network
from time import sleep

def wifi_connect(ssid, password):
    # Disable access point
    network.WLAN(network.AP_IF).active(False)
    network.WLAN(network.STA_IF).active(False)
    sleep(0.5)
    # Enable station interface
    sta = network.WLAN(network.STA_IF)
    sta.active(True)

    if not sta.isconnected():
        sta.connect(ssid, password)  # connect to AP with password
        # wait for WiFi
        for i in range(20):
            if sta.isconnected():
                return sta.ifconfig()
            else:
                print("WIFI not ready. Wait...")
                sleep(2)
    else:
        return sta.ifconfig()

    return None  # Return None if not connected
