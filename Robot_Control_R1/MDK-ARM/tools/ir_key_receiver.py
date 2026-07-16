import argparse
import sys
import time

import serial
from serial.tools import list_ports


BAUDRATE = 115200
ENTER_EXTERNAL_LEARN = bytes.fromhex("68 07 00 FF 20 1F 16")
EXIT_EXTERNAL_LEARN = bytes.fromhex("68 07 00 FF 21 20 16")

TEMPLATES = {
    "KEY1": bytes.fromhex(
        "68 7B 00 00 22 7A 48 51 8C 01 4D 47 4E 6B 52 8C 01 46 4B 4A 4A 4E 6B 52 67 4D 8D 01 4B BB 01 4E FF 0B 7E 45 49 94 01 4D 47 4E 6B 4C 8E 01 51 43 4A 4E 4A 6B 4D 6A 4E 8F 01 4A B8 01 50 FC 0B 80 01 46 4A 91 01 51 44 4A 6F 4A 91 01 4D 47 52 43 4E 6B 51 68 46 94 01 51 B8 01 44 83 0C 80 01 46 51 8C 01 51 44 4D 6A 51 8C 01 4D 47 49 4B 4D 69 49 73 4E 8C 01 50 B5 01 50 12 16"
    ),
    "KEY2": bytes.fromhex(
        "68 7B 00 00 22 7E 45 4D 90 01 52 43 4D 6B 4D 8E 01 51 43 51 43 4E 6B 4D 8E 01 51 8C 01 51 44 4D C8 0C 7F 48 49 90 01 52 42 4E 6B 4D 8D 01 51 44 4E 47 4E 6B 4E 8D 01 50 90 01 4A 47 4E C8 0C 83 01 43 51 8C 01 4A 48 4D 6B 51 8C 01 4D 48 49 48 50 68 51 8D 01 4D 8D 01 51 43 51 C7 0C 82 01 44 4D 90 01 4D 48 4D 69 50 8D 01 50 44 4C 48 49 6C 4D 90 01 51 8B 01 50 44 50 C0 16"
    ),
    "KEY3": bytes.fromhex(
        "68 7A 00 00 22 7F 43 4E 90 01 4D 48 49 6C 51 8D 01 51 44 4D 47 4A 91 01 51 B5 01 4A 6C 51 68 51 FB 0B 7C 47 4D 90 01 4E 47 4D 69 4D 90 01 4D 47 4D 47 4D 8E 01 4D B8 01 4D 6A 50 68 51 FC 0B 80 01 44 4D 90 01 51 43 4D 6C 4D 8D 01 4D 47 50 44 51 8A 01 53 B2 01 4D 69 4C 6C 50 FD 0B 7B 48 4D 90 01 50 44 51 68 49 91 01 50 44 51 44 50 8B 01 4F B5 01 4D 6C 51 68 4A 83 16"
    ),
}


def frame_payload(frame):
    # 68 len_l len_h 00 22 payload checksum 16
    return frame[5:-2]


def decode_durations(data):
    durations = []
    index = 0
    while index < len(data):
        value = data[index]
        if value >= 0x80 and index + 1 < len(data):
            durations.append(value | (data[index + 1] << 8))
            index += 2
        else:
            durations.append(value)
            index += 1
    return durations


def duration_symbol(duration):
    if duration < 95:
        return "S"
    if duration < 180:
        return "M"
    if duration < 800:
        return "L"
    return "G"


def feature_sequence(frame):
    return "".join(duration_symbol(value) for value in decode_durations(frame_payload(frame)))


def frame_to_hex(frame):
    return " ".join(f"{byte:02X}" for byte in frame)


def declared_frame_length(frame):
    if len(frame) < 3:
        return 0
    return frame[1] | (frame[2] << 8)


def checksum_ok(frame):
    return (
        len(frame) >= 7
        and declared_frame_length(frame) == len(frame)
        and frame[-1] == 0x16
        and ((sum(frame[3:-2]) & 0xFF) == frame[-2])
    )


def read_frame(port):
    while True:
        byte = port.read(1)
        if not byte:
            return None
        if byte[0] == 0x68:
            break

    length_bytes = port.read(2)
    if len(length_bytes) != 2:
        return None

    frame_length = length_bytes[0] | (length_bytes[1] << 8)
    if frame_length < 7 or frame_length > 512:
        return None

    rest = port.read(frame_length - 3)
    if len(rest) != frame_length - 3:
        return None

    return bytes([0x68]) + length_bytes + rest


def levenshtein(a, b):
    previous = list(range(len(b) + 1))
    for row_index, a_char in enumerate(a, 1):
        current = [row_index]
        for col_index, b_char in enumerate(b, 1):
            current.append(
                min(
                    previous[col_index] + 1,
                    current[-1] + 1,
                    previous[col_index - 1] + (0 if a_char == b_char else 1),
                )
            )
        previous = current
    return previous[-1]


UNIT_FEATURES = {
    "KEY1": "MSSLSSSMSLSSSSSMSMSLSLS",
    "KEY2": "MSSLSSSMSLSSSSSMSLSLSSS",
    "KEY3": "MSSLSSSMSLSSSSSLSLSMSMS",
}


def unit_match_score(sequence, unit):
    best_distance = 999
    hit_count = 0
    unit_len = len(unit)
    min_window = max(1, unit_len - 3)
    max_window = unit_len + 3

    for window_len in range(min_window, max_window + 1):
        if len(sequence) < window_len:
            continue
        for start in range(0, len(sequence) - window_len + 1):
            distance = levenshtein(sequence[start:start + window_len], unit)
            if distance < best_distance:
                best_distance = distance
            if distance <= 1:
                hit_count += 1

    return float(best_distance), hit_count


def compare_score(frame, key_name):
    return unit_match_score(feature_sequence(frame), UNIT_FEATURES[key_name])


def classify(frame, max_score, min_gap):
    scored = []
    for name in UNIT_FEATURES:
        distance, hits = compare_score(frame, name)
        scored.append((distance, -hits, name, hits))

    scores = sorted(
        scored,
        key=lambda item: (item[0], item[1], item[2]),
    )
    best_score, _best_hits_sort, best_name, best_hits = scores[0]
    second_score = scores[1][0] if len(scores) > 1 else 9999.0
    accepted = best_score <= max_score and (second_score - best_score) >= min_gap and best_hits > 0
    return best_name if accepted else "UNKNOWN", scores


def scores_to_text(scores):
    return ", ".join(
        f"{name}:d{distance:.0f}/h{hits}"
        for distance, _neg_hits, name, hits in scores
    )


def print_ports():
    ports = list(list_ports.comports())
    if not ports:
        print("No COM ports found.")
        return

    print("Available COM ports:")
    for item in ports:
        print(f"  {item.device}: {item.description}")


def main():
    parser = argparse.ArgumentParser(description="IR learning module upper-computer key recognizer.")
    parser.add_argument("--port", help="Serial port, for example COM5.")
    parser.add_argument("--baud", type=int, default=BAUDRATE, help="Serial baudrate.")
    parser.add_argument("--max-score", type=float, default=1.0, help="Max accepted unit feature edit distance.")
    parser.add_argument("--min-gap", type=float, default=1.0, help="Minimum distance gap between best and second best.")
    parser.add_argument("--once", action="store_true", help="Exit after one external IR frame.")
    parser.add_argument("--list-ports", action="store_true", help="List COM ports and exit.")
    parser.add_argument("--show-raw", action="store_true", help="Print raw HEX for UNKNOWN frames.")
    args = parser.parse_args()

    if args.list_ports:
        print_ports()
        return 0
    if not args.port:
        parser.error("--port is required unless --list-ports is used.")

    with serial.Serial(args.port, args.baud, timeout=0.15) as port:
        print(f"Opened {args.port} at {args.baud}. Press Ctrl+C to stop.")
        print("Waiting for KEY1/KEY2/KEY3 IR frames...")
        last_arm_time = 0.0

        try:
            while True:
                now = time.time()
                if now - last_arm_time >= 0.8:
                    port.write(ENTER_EXTERNAL_LEARN)
                    last_arm_time = now

                frame = read_frame(port)
                if frame is None:
                    continue

                if not checksum_ok(frame):
                    print(f"BAD FRAME len={len(frame)} hex={frame_to_hex(frame)}")
                    continue

                command = frame[4] if len(frame) > 4 else None
                if command != 0x22:
                    continue

                key_name, scores = classify(frame, args.max_score, args.min_gap)
                score_text = scores_to_text(scores)
                print(f"{time.strftime('%H:%M:%S')} {key_name} len={len(frame)} scores[{score_text}]")

                if key_name == "UNKNOWN":
                    feature = feature_sequence(frame)
                    print(f"  feature: {feature[:240]}{'...' if len(feature) > 240 else ''}")
                    if args.show_raw:
                        print(f"  raw: {frame_to_hex(frame)}")

                port.write(ENTER_EXTERNAL_LEARN)
                last_arm_time = time.time()

                if args.once:
                    break
        except KeyboardInterrupt:
            print()
        finally:
            port.write(EXIT_EXTERNAL_LEARN)
            print("Stopped.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
