#ifndef MY_HEADER_H
#define MY_HEADER_H
    #if !defined(_BMS) && !defined(_KELLY)
        #error "COMPILATION FAILED: Must specify a component."
    #endif
    #include <Arduino.h>
    #include <mcp_can.h>
    #define SPI_CS_PIN 9
    #define STATE_DURATION 500
    #define BROADCAST_INTERVAL_MS 100

    #ifdef DEBUG_ON
        #define DEBUG_PRINTLN(x) Serial.println(x)
        #define DEBUG_PRINT(x) Serial.print(x)
    #else
        #define DEBUG_PRINTLN(x)
        #define DEBUG_PRINT(x)
    #endif

#endif