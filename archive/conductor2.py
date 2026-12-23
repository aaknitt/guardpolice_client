import socket
import time
import os
import subprocess
import threading
import SoapySDR
import numpy as np
import wave

#startup sequence:
# first run:
#  SoapySDRServer --bind
# then start rtl_airband
# then run this script


# Configuration
UDP_IP = "0.0.0.0"  # Listen for UDP packets from rtl_airband
UDP_PORT = 5555      # Match this to rtl_airband's UDP output port
WAV_FILE = "recordings/full_bandwidth.wav"
IQ_FILE = "recordings/full_bandwidth.iq"
CHANNEL_FILE = "recordings/channel_bandwidth.iq"
# CSDR_FILTER_CMD = "csdr convert_u8_f | csdr bandpass_fir_fft_cc 0.1 0.2 0.03 | csdr convert_f_u8"
CSDR_FILTER_CMD = "csdr convert_s8_f | csdr shift_addition_cc -0.427 | csdr bandpass_fir_fft_cc 0.1 0.2 0.03 | csdr convert_f_s8"


REMOTE_ADDRESS = "tcp://127.0.0.1:55132"  # Change to your SoapySDRServer IP
SAMPLE_RATE = 2.048e6
CENTER_FREQ = 126.0e6
GAIN = 40
BUFFER_SIZE = 4096  # Number of samples per read


def cs8_to_pcm16(iq_samples: np.ndarray) -> np.ndarray:
    """Convert signed 8-bit IQ interleaved samples to signed 16-bit PCM."""
    return (iq_samples.astype(np.int16) << 8)

# Initialize UDP server
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))
sock.settimeout(.2)

print(f"Listening for UDP audio packets on {UDP_IP}:{UDP_PORT}...")

sdr = SoapySDR.Device({"driver": "remote", "remote": REMOTE_ADDRESS})
rx_stream = sdr.setupStream(SoapySDR.SOAPY_SDR_RX, SoapySDR.SOAPY_SDR_CS8)

last_packet_time = 0
recording = False
iq_file = None
wav_file = None


def handle_recording():
    buff = np.array([0] * BUFFER_SIZE, np.int8)
    print(" AUDIO DETECTED: Starting IQ recording...")
    sdr.activateStream(rx_stream)

    # Open file for writing IQ samples
    iq_file = open(IQ_FILE, "wb")
    wav_file = wave.open(WAV_FILE, 'wb')
    wav_file.setnchannels(2)  # Stereo (I = left, Q = right)
    wav_file.setsampwidth(2)  # 16-bit per channel
    wav_file.setframerate(SAMPLE_RATE)  # Set the sample rate
    # Capture IQ data from rtl_tcp while audio is active
    while recording:
        # Read samples
        sr = sdr.readStream(rx_stream, [buff], len(buff))
        if sr.ret > 0:
            print(f"{sr.ret} - {time.time()}")
            iq_file.write(buff[:sr.ret*2].tobytes())
            valid_samples = buff[:sr.ret * 2]
            wav_samples = cs8_to_pcm16(valid_samples)
            wav_file.writeframes(wav_samples.tobytes())
    print(" NO AUDIO: Stopping IQ recording...")
    sdr.deactivateStream(rx_stream)

    # Close IQ file
    if iq_file:
        iq_file.close()
        wav_file.close()
        iq_file = None
        wav_file = None

    # Process IQ file with csdr to extract channel recording
    print(" Processing IQ file to extract channel...")
    subprocess.run(f"cat {IQ_FILE} | {CSDR_FILTER_CMD} > {CHANNEL_FILE}", shell=True)
    # Read raw 8-bit IQ data
    with open(CHANNEL_FILE, "rb") as iq_file:
        iq_data = np.frombuffer(iq_file.read(), dtype=np.int8)

    wav_samples = cs8_to_pcm16(iq_data)

    # Write to WAV file
    with wave.open(CHANNEL_FILE.replace(".iq",".wav"), "wb") as wav_file:
        wav_file.setnchannels(2) 
        wav_file.setsampwidth(2)
        wav_file.setframerate(SAMPLE_RATE)
        wav_file.writeframes(wav_samples.tobytes())

    print(f"Converted {CHANNEL_FILE} to {CHANNEL_FILE.replace('.iq','.wav')}")
print("Waiting for incoming UDP audio packets...")

while True:
    try:
        # Receive UDP packet
        data, addr = sock.recvfrom(1024)  # Adjust buffer size as needed
        last_packet_time = time.time()
        if not recording:
            recording = True
            thread = threading.Thread(target=handle_recording)
            thread.start()
        # Check for silence (no packets for 0.5 seconds)
        if recording and (time.time() - last_packet_time >= 0.5):
            recording = False
    except socket.timeout:
        last_packet_time = time.time()
        recording = False
    except KeyboardInterrupt:
        print("\nExiting...")
        recording = False
        break

sock.close()
