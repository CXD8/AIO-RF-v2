# AIO-RF-v2
# Overview/Why?  
It serves as a all-in-one RF platform built around the ESP32 C5, combining both 2.4ghz + 5ghz Wi-Fi, Bluetooth, and sub-GHz RF into a single battery-powered device with a 2.8" LCD display and USB Type-C charging and battery integration.  
This device consolidates many features and a wide range of protocols and frequencies into one clean, portable device for wireless experimentation and IoT development.    

# Use Cases
Hardware testing, security research, and education
- Channel Congestion Mapping, Visualising RSSI/Strength using both ESP C5 5ghz capability, E01-ML01SP4 2.4 ghz modules and CC1101 sub ghz
- Interact with sub ghz wireless systems using CC1101 module
- BLE Interaction, emulate BLE devices or test proximity/connectivity using ESP32 C5


# Start Guide:  
Connect via USB Type-C to flash firmware via your preferred flashing software through the USBC port, or choose to flash directly through the exposed tx and rx pins (before jumping connection to the modules. The MCP73871 handles battery charging path. Warning that the onboard battery controller does not have a cut-off threshold, a protected battery must be used. Refer to charging controller MCP73871-2CCI/ML for appropriate battery specifications. A battery is not required, it can be powered directly through USB-C.  

# PCB  
![PCB](images/PCB-3D.PNG)
![PCB](images/PCB-L1.PNG)
# Schematic  
![PCB](images/sch_s2.PNG)
![PCB](images/sch_s1.PNG)

# Housing  
![Housing](images/image.png)
  
**Bill of Materials**  
| Value | Description | Designator | Quantity | Part # | Unit Price (USD) | Total Price (USD) | Purchase Link |
| :--- | :--- | :--- | ---: | :--- | ---: | ---: | :--- |
| 100nF | 100nF (104) ±10% 50V | C2, C4, C7,... | 5 | C1591 | $0.0082 | $0.04 | [LCSC](https://www.lcsc.com/product-detail/C1591.html) |
| 4.7uF | 4.7uF (475) ±10% 16V | C1 | 1 | C19666 | $0.0299 | $0.03 | [LCSC](https://www.lcsc.com/product-detail/C19666.html) |
| 10uF | 10uF (106) | C3, C5, C6,... | 5 | C19702 | $0.0308 | $0.15 | [LCSC](https://www.lcsc.com/product-detail/C19702.html) |
| E01-ML01SP4 | 2.4GHz Wireless Module | U3, U4 | 2 | C97340 | $4.5201 | $9.04 | [LCSC](https://www.lcsc.com/product-detail/C97340.html) |
| 10kΩ | Resistor 10kΩ | R1, R2 | 2 | C98220 | $0.0034 | $0.01 | [LCSC](https://www.lcsc.com/product-detail/C98220.html) |
| 5.1kΩ | Resistor 5.1kΩ | R3, R4 | 2 | C105580 | $0.0023 | $0.00 | [LCSC](https://www.lcsc.com/product-detail/C105580.html) |
| TS-1088-AR02016 | Tactile Switch SPST | SW1, SW2 | 2 | C720477 | $0.0504 | $0.10 | [LCSC](https://www.lcsc.com/product-detail/C720477.html) |
| E07-400M10S | CC1101 Wireless Module | U2 | 1 | C2965513 | $3.2173 | $3.22 | [LCSC](https://www.lcsc.com/product-detail/C2965513.html) |
| TYPE-C 16P QTWT | USB Type-C 16-Pin Receptacle | J1 | 1 | C5187472 | $0.0713 | $0.07 | [LCSC](https://www.lcsc.com/product-detail/C5187472.html) |
| ESPC5-32E-H4 | ESP32-C5 Wireless Module | U1 | 1 | C52139915 | $4.1374 | $4.14 | [LCSC](https://www.lcsc.com/product-detail/C52139915.html) |
| LCD | 2.8" SPI Touch Display | LCD1 | 1 | N/A | ~$10.76 | $10.76 | [AliExpress](https://aliexpress.com/item/1005010008924503.html) 
| - | PCB + Shipping | - | 1 | N/A | $35 | $35 | jlcpcb.com |
| **TOTAL** | | | **62.66** | | | **$62.66** | |
  

**Changelog**  
-


