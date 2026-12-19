# boot.py -- run on boot to configure USB and filesystem
# Put app code in main.py

import machine
import pyb

from pyb import Pin
Pin(Pin.cpu.C7,  Pin.OUT_PP, value=0)   # right nSLP -> driver asleep
Pin(Pin.cpu.C9,  Pin.OUT_PP, value=0)   # left nSLP
Pin(Pin.cpu.A15, Pin.OUT_PP, value=0)   # right PWM low
Pin(Pin.cpu.B3,  Pin.OUT_PP, value=0)   # left PWM low

#pyb.main('main.py') # main script to run after this one
#pyb.usb_mode('VCP+MSC') # act as a serial and a storage device
#pyb.usb_mode('VCP+HID') # act as a serial device and a mouse
#import network
#network.country('US') # ISO 3166-1 Alpha-2 code, eg US, GB, DE, AU or XX for worldwide
#network.hostname('...') # DHCP/mDNS hostname
