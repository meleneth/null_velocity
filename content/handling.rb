# Short repeatable proving ground: boosts, lane changes, bank and conduit seam.
track :handling_lab, width: :medium do
  straight length: 180_000
  curve length: 200_000, turn: 50, bank: -35, sweep: 120, width: :big
  straight length: 180_000, sweep: 360, width: :medium
  curve length: 240_000, turn: -60, bank: 35, sweep: 360
  straight length: 180_000, sweep: 0, width: :small
  straight length: 160_000, width: :medium

  boost at: 60_000, lateral: 0, half_width: 3_000
  boost at: 140_000, lateral: 0, half_width: 3_000
  barrier at: 240_000, lateral: 0, half_width: 2_000
  target at: 430_000, lateral: 4_000, half_width: 1_000
  repair at: 870_000, lateral: 0
  boost at: 1_000_000, lateral: 0, half_width: 2_500

  traffic at: 100_000, lateral: -4_000, speed: 300
  hostile at: 600_000, lateral: 3_000, speed: 300
end
