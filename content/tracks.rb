# Original course: suspended industrial causeway, with sweeping banked turns.
track :glass_relay, width: 16_000 do
  straight length: 140_000
  curve length: 220_000, turn: 42, bank: -28
  straight length: 170_000, bank: 0
  curve length: 280_000, turn: -70, bank: 38
  curve length: 210_000, turn: 45, bank: -25
  straight length: 200_000, bank: 0
  curve length: 190_000, turn: -25, bank: 20
  straight length: 180_000, bank: 0

  boost at: 110_000, lateral: 0, half_width: 2_000
  barrier at: 295_000, lateral: 0, half_width: 1_500
  boost at: 490_000, lateral: -4_000, half_width: 1_800
  barrier at: 700_000, lateral: -3_000, half_width: 1_800
  barrier at: 850_000, lateral: 3_000, half_width: 1_800
  boost at: 1_130_000, lateral: 3_000, half_width: 1_800
  barrier at: 1_340_000, lateral: 0, half_width: 2_000
  boost at: 1_470_000, lateral: 0, half_width: 2_500
end
