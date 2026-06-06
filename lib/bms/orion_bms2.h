#ifndef MY_HEADER_BMS
#define MY_HEADER_BMS
    #include <stdint.h>
    #include <header.h>
    typedef enum { IDLE, CHARGING, DISCHARGING, FAULT } BmsState;

    typedef struct {
        unsigned long id0;
        unsigned long id2;
        unsigned long id3;
        uint32_t bitrate;
    } OrionConfig;

    class OrionBms2 {
        public:
            OrionConfig   cfg;
            BmsState      state;
            unsigned long lastStateChange;
            unsigned long lastBroadcast;
            byte          rollingCounter;
            MCP_CAN* can;

            int16_t  packCurrent;
            uint16_t packVoltage;
            uint16_t packOpenVoltage;
            uint8_t  packSoc;
            uint8_t  packCcl;
            int8_t   highTemp;
            int8_t   lowTemp;
            uint16_t dtcFlags;
            uint8_t  relayState;

            OrionBms2(const OrionConfig& config, MCP_CAN* mcp);
            void applyState();
            void updateState();
            void broadcast();

        private:
            void sendMsg0();
            void sendMsg2();
            void sendMsg3();

            /** @brief Returns the sum of the first @p len bytes modulo 256. */
            static byte checksum(const byte* buf, byte len) {
            uint16_t sum = 0;
            for (byte i = 0; i < len; ++i) sum += buf[i];
            return static_cast<byte>(sum & 0xFF);
            }
    };
#endif