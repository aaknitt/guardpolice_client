import SoapySDR
from SoapySDR import *  # SOAPY_SDR_ constants
import numpy as np

args = "driver=rtltcp,rtltcp=127.0.0.1"
sdr = SoapySDR.Device(args)

# Set sample rate and frequency
sdr.setSampleRate(SOAPY_SDR_RX, 0, 2.4e6)
sdr.setFrequency(SOAPY_SDR_RX, 0, 118e6)

# Setup a stream (complex floats)
rxStream = sdr.setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32)
sdr.activateStream(rxStream)

# Allocate buffer
buff = np.array([0]*4096, np.complex64)

print("Streaming...")
for i in range(1000):  # Adjust to stream longer
    sr = sdr.readStream(rxStream, [buff], len(buff))
    if sr.ret > 0:
        print(f"Received {sr.ret} samples")
    else:
        print(f"Read error: {sr.ret}")

sdr.deactivateStream(rxStream)
sdr.closeStream(rxStream)
