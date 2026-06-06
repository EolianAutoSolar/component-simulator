#ifndef MY_HEADER_KELLY
#define MY_HEADER_KELLY
    #include <header.h>

    #define CAL_TPS_DEAD_ZONE_LOW 10
    #define CAL_BRAKE_DEAD_ZONE_LOW 10
    #define CAL_TPS_DEAD_ZONE_HIGH 245
    #define CAL_BRAKE_DEAD_ZONE_HIGH 245

    typedef struct {
        const char*   name;
        unsigned long queryId;
        unsigned long responseId;
    } KellyConfig;
    
    typedef enum { IDLE, ACCELERATING, BRAKING, ERROR_STATE } KellyState;

    class KellyController {
        public:
            KellyConfig  cfg;
            KellyState     state;
            unsigned long lastStateChange;
            MCP_CAN *can;

            byte     tpsAd;
            byte     brakeAd;
            uint16_t rpm;
            byte     pwm;
            uint16_t errorCode;

            KellyController(const KellyConfig&, unsigned long startOffset, MCP_CAN *mcp);

            void applyState();
            void updateState();
            void handleQuery(byte* rxBuf, byte len);
    };

#endif