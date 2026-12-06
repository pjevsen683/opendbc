from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.volkswagen import mebcan
from opendbc.car.volkswagen.values import CAR, DBC


def bits(x, start, n):
  return (x >> start) & ((1 << n) - 1)


def decode(data):
  """Little-endian fields of Strukturen_01, as in the DBC."""
  x = int.from_bytes(data, "little")
  slots = []
  for ib, vb in zip((16, 22, 28, 34, 40, 46), (64, 96, 128, 160, 192, 224)):
    slots.append((bits(x, ib, 6), bits(x, vb, 12) * 0.0625 - 3.75,
                  bits(x, vb + 12, 10) * 0.065 - 33.28, bits(x, vb + 22, 10) * 0.25 - 128))
  return x, slots


PACKER = CANPacker(DBC[CAR.CUPRA_TAVASCAN_MK1][Bus.pt])


def test_without_objects_the_slots_stay_empty():
  _, data, _ = mebcan.create_radar_objects(PACKER, 0)
  x, slots = decode(data)
  assert all(s[0] == 0 for s in slots)


def test_objects_land_in_their_slots_like_the_stock_radar_sends_them():
  objects = [0.0] * 24
  objects[0:4] = [5, 42.0, 0.3, -1.5]       # Same_01
  objects[4:8] = [9, 18.5, 3.6, 2.0]        # Left_01
  objects[20:24] = [12, 95.0, -3.9, 0.0]    # Right_02
  _, data, _ = mebcan.create_radar_objects(PACKER, 0, objects)
  x, slots = decode(data)
  assert slots[0][0] == 5 and abs(slots[0][1] - 42.0) < 0.07 and abs(slots[0][2] - 0.3) < 0.07 and abs(slots[0][3] + 1.5) < 0.26
  assert slots[1][0] == 9 and abs(slots[1][1] - 18.5) < 0.07 and abs(slots[1][2] - 3.6) < 0.07
  assert slots[5][0] == 12 and abs(slots[5][2] + 3.9) < 0.07
  assert slots[2][0] == 0 and slots[3][0] == 0 and slots[4][0] == 0
  # Unknown_02 is 2 in every stock frame recorded.
  assert bits(x, 52, 2) == 2
