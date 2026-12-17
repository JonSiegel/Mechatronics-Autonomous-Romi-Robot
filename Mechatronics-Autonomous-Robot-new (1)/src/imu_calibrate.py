# Lab 0x06: JSON storage used at startup, before the scheduler starts.
# Motors remain disabled during calibration. Startup code handles file errors.
# calibration is a dictionary with three lists or tuples of length 13:
#   "channels": printed sensor numbers in driver order (not MCU pin names).
#   "black": measured average ADC counts on black, in that same order.
#   "white": measured average ADC counts on white, in that same order.
# Store ADC counts (0-4095), not normalized weights. Convert ulab arrays to
# ordinary lists with .tolist() before storing them. JSON loads arrays as lists.

import json


def validate_calibration(calibration):
    if not isinstance(calibration, list):
        raise ValueError("Calibration must be a list")

    if len(calibration) != 22:
        raise ValueError("Calibration must contain 22 bytes")

    if any(not isinstance(x, int) or x < 0 or x > 255
           for x in calibration):
        raise ValueError("Invalid calibration byte")

    return calibration

def save_calibration(filename, calibration):
    calibration = list(calibration)
    # Validate before opening the destination, then write the JSON file.
    validate_calibration(calibration)
    with open(filename, "w") as file:
        json.dump(calibration, file)

def load_calibration(filename, calibration):
    # Read and validate; startup code reports errors or repeats calibration.
    with open(filename, "r") as file:
        calibration = json.load(file)
    return bytes(calibration)


# Usage in your startup code, AFTER measuring all channels on black, then white:
# from line_calibration import save_calibration, load_calibration
# channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
# Reorder channels if your driver reads them in a different order.
# black_averages and white_averages each contain 13 measured numbers, ordered
# exactly like channels; they come from your captures, not from this helper.
# calibration = {
#     "channels": channels,
#     "black": list(black_averages),
#     "white": list(white_averages),
# }
# min_span = 10  # Example ADC-count threshold; choose for your contrast/noise.
# save_calibration("line_calibration.json", calibration, channels, min_span)
# At a later startup, reuse the file only if sensing conditions are unchanged:
# calibration = load_calibration("line_calibration.json", channels, min_span)
# white = calibration["white"]  # white[i] belongs to channels[i].
# black = calibration["black"]  # black[i] belongs to that same channels[i].
