import socket
import time
import os
import subprocess

# Configuration
UDP_IP = "0.0.0.0"  # Listen for UDP packets from rtl_airband
UDP_PORT = 5555      # Match this to rtl_airband's UDP output port
RTL_TCP_HOST = "127.0.0.1"
RTL_TCP_PORT = 1234
IQ_FILE = "/tmp/full_bandwidth.iq"
CHANNEL_FILE = "/tmp/channel_bandwidth.wav"
CSDR_FILTER_CMD = "csdr fir_decimate_cc 10 | csdr convert_iq_to_float | csdr bandpass_fir_fft_cc 0.1 0.2 0.03 | csdr convert_float_to_s16"

# Initialize UDP server
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))

print(f"Listening for UDP audio packets on {UDP_IP}:{UDP_PORT}...")

last_packet_time = 0
recording = False
tcp_socket = None
iq_file = None

def start_recording():
    global tcp_socket, iq_file, recording, last_packet_time

    if recording:
        return  # Already recording, no need to restart

    print(" AUDIO DETECTED: Starting IQ recording...")

    # Connect to rtl_tcp server
    tcp_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    tcp_socket.connect((RTL_TCP_HOST, RTL_TCP_PORT))

    # Skip the first 12 bytes of header data
    tcp_socket.recv(12)

    # Open file for writing IQ samples
    iq_file = open(IQ_FILE, "wb")

    recording = True
    last_packet_time = time.time()

def stop_recording():
    global tcp_socket, iq_file, recording

    if not recording:
        return  # Already stopped

    print(" NO AUDIO: Stopping IQ recording...")

    # Close TCP socket
    if tcp_socket:
        tcp_socket.close()
        tcp_socket = None

    # Close IQ file
    if iq_file:
        iq_file.close()
        iq_file = None

    recording = False

    # Process IQ file with csdr to extract channel recording
    print(" Processing IQ file to extract channel...")
    subprocess.run(f"cat {IQ_FILE} | {CSDR_FILTER_CMD} > {CHANNEL_FILE}", shell=True)

print("Waiting for incoming UDP audio packets...")

while True:
    try:
        # Receive UDP packet
        data, addr = sock.recvfrom(1024)  # Adjust buffer size as needed
        last_packet_time = time.time()

        if not recording:
            start_recording()

        # Capture IQ data from rtl_tcp while audio is active
        if recording:
            iq_data = tcp_socket.recv(2048)  # Read IQ samples
            iq_file.write(iq_data)

        # Check for silence (no packets for 0.5 seconds)
        if recording and (time.time() - last_packet_time > 0.5):
            stop_recording()

    except KeyboardInterrupt:
        print("\nExiting...")
        stop_recording()
        break

sock.close()
