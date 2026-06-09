# STM32-Based-Solar-Tracker
Utilizing the STM32 L4A6ZG nucleo board, h bridge, rtc, and adc, a solar tracker was created for the solar powered table outside engineering east at Cal Poly.
Ensure to enable SPI1 and I2C 1 through the .ioc as the intialization code does not enable these automatially.
Look through all .c files to find out which pins connect to which ports from ADC->STM, RTC->STM, H-BRIDGE->STM
