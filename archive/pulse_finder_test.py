import soundfile as sf
import numpy as np

fname = 'recordings/1738516091_gp2.wav'

# Read the WAV file
data, samplerate = sf.read(fname, dtype='float32')

# Process the data
data_array = np.array(data)
left_data = data_array[:, 0]
right_data = data_array[:, 1]
mag_data = np.sqrt(left_data**2 + right_data**2)
last_two_seconds_data = mag_data[-samplerate*2:]
len_without_last_two_seconds = len(mag_data)-len(last_two_seconds_data)

# Calculate the midpoint
midval = (max(last_two_seconds_data) + min(last_two_seconds_data)) / 2
print(f"Max: {max(last_two_seconds_data)}, Min: {min(last_two_seconds_data)}, Midpoint: {midval}")

# Number of consecutive samples to check
window_size = 22000

# Find the first index where the condition is met
for i in range(len(last_two_seconds_data) - window_size + 1):
    if np.all(last_two_seconds_data[i:i + window_size] < midval*.5):
        first_index = i
        break
else:
    first_index = None  # If no such window is found

# Output the result
if first_index is not None:
    index_in_original_file = first_index + len_without_last_two_seconds
    print(f"First index: {first_index} - {index_in_original_file} in original file")
    print(f"Time of first index: {first_index / samplerate:.6f} seconds")
else:
    print("No such segment found.")
