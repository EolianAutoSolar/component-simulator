#include <header.h>
#ifdef _BMS
    #include <orion_bms2.h>
#elif _KELLY
    #include <kelly.h>
#endif

MCP_CAN CAN(SPI_CS_PIN);
    
#ifdef _BMS
    const OrionConfig BMS_CONFIG = { 0x6B0, 0x6B2, 0x6B3, CAN_500KBPS };
    OrionBms2 bms(BMS_CONFIG, &CAN);
#elif _KELLY
    const KellyConfig LEFT_CONFIG  = { "LEFT",  0x01, 0x64 };
    const KellyConfig RIGHT_CONFIG = { "RIGHT", 0x01, 0xC8 };
    KellyController leftMotor(LEFT_CONFIG, 0, &CAN);
    KellyController rightMotor(RIGHT_CONFIG, STATE_DURATION / 2,  &CAN);
#endif

void setup() {
    Serial.begin(115200);
    Serial.println("Start of the Arduino");


    #ifdef _BMS
        if (CAN.begin(MCP_ANY, bms.cfg.bitrate, MCP_16MHZ) == CAN_OK) {
            DEBUG_PRINTLN("CAN Init OK!");
        } else {
            DEBUG_PRINTLN("CAN Init Failed! Check connections and CS pin.");
            while (1);
        }
        CAN.setMode(MCP_NORMAL);

        DEBUG_PRINTLN("Orion BMS 2 simulator started.");
    #elif _KELLY
        if (CAN.begin(MCP_ANY, CAN_1000KBPS, MCP_16MHZ) == CAN_OK) {
            DEBUG_PRINTLN("CAN Init OK!");
        } else {
            DEBUG_PRINTLN("CAN Init Failed! Check connections and CS pin.");
            while (1);
        }
        CAN.setMode(MCP_NORMAL);

        DEBUG_PRINTLN("Kelly simulator started.");
    #endif
}

void loop() {
    #ifdef _BMS
        bms.updateState();

        if (millis() - bms.lastBroadcast >= BROADCAST_INTERVAL_MS) {
            bms.lastBroadcast = millis();
            bms.broadcast();
        }
    #elif _KELLY
        leftMotor.updateState();
        rightMotor.updateState();

        unsigned long rxId;
        byte len = 0;
        byte rxBuf[8];

        if (CAN.checkReceive() != CAN_MSGAVAIL) return;
        CAN.readMsgBuf(&rxId, &len, rxBuf);

        if (rxId == leftMotor.cfg.queryId)
            leftMotor.handleQuery(rxBuf, len);
        if (rxId == rightMotor.cfg.queryId)
            rightMotor.handleQuery(rxBuf, len);
    #endif
}