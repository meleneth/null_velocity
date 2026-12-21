# Original course: suspended industrial causeway through a twisting enclosed conduit.
track :glass_relay do
  straight length: 140_000, width: :medium
  curve length: 220_000, turn: 42, bank: -28, pitch: 12, sweep: 90, width: :big
  straight length: 170_000, bank: 0, pitch: -8, sweep: 360, width: :medium
  curve length: 280_000, turn: -70, bank: 38, pitch: 0, sweep: 360
  curve length: 210_000, turn: 45, bank: -25, pitch: 14, sweep: 360
  straight length: 200_000, bank: 0, pitch: -10, sweep: 0
  curve length: 190_000, turn: -25, bank: 20, pitch: -4, sweep: 140, width: :big
  straight length: 180_000, bank: 0, width: :big

  target at: 65_000, lateral: 0, half_width: 800
  boost at: 110_000, lateral: 0, half_width: 2_000
  target at: 205_000, lateral: -2_500, half_width: 850
  barrier at: 295_000, lateral: 0, half_width: 1_500
  repair at: 350_000, lateral: 0
  target at: 390_000, lateral: 3_000, half_width: 950
  boost at: 490_000, lateral: -4_000, half_width: 1_800
  target at: 560_000, lateral: 4_500, half_width: 900, points: 350
  target at: 635_000, lateral: -6_000, half_width: 900, points: 350
  barrier at: 700_000, lateral: -3_000, half_width: 1_800
  repair at: 760_000, lateral: 0
  target at: 785_000, lateral: 0, half_width: 900
  barrier at: 850_000, lateral: 3_000, half_width: 1_800
  target at: 970_000, lateral: 5_500, half_width: 900, points: 350
  boost at: 1_130_000, lateral: 3_000, half_width: 1_800
  repair at: 1_190_000, lateral: 0
  target at: 1_230_000, lateral: -2_500, half_width: 900
  barrier at: 1_340_000, lateral: 0, half_width: 2_000
  boost at: 1_470_000, lateral: 0, half_width: 2_500
  traffic at: 150_000, lateral: 0, speed: 350, weave: 2_000
  traffic at: 290_000, lateral: -6_500, speed: 420, weave: 1_500
  hostile at: 430_000, lateral: 4_000, speed: 300, weave: 1_500
  traffic at: 620_000, lateral: 4_500, speed: 380, weave: 2_000
  hostile at: 830_000, lateral: -5_000, speed: 330, weave: 2_000
  traffic at: 1_030_000, lateral: 0, speed: 420, weave: 3_000
  hostile at: 1_230_000, lateral: 6_000, speed: 360, weave: 2_000
  traffic at: 1_410_000, lateral: -7_500, speed: 480, weave: 2_000

  fork left: :cinder_cut, right: :relay_express

end


# Short, technical route: tighter corners and staggered barriers.
track :cinder_cut, width: :medium do
  curve length: 100_000, turn: -48, bank: 32, pitch: -12, sweep: 90
  curve length: 120_000, turn: 64, bank: -42, pitch: 16, sweep: 160, width: :small
  curve length: 100_000, turn: -35, bank: 28, pitch: 0, sweep: 80
  straight length: 100_000, bank: 0, pitch: 0, sweep: 0, width: :medium

  target at: 30_000, lateral: 0, half_width: 700, points: 300
  boost at: 65_000, lateral: -1_800, half_width: 900
  target at: 95_000, lateral: 1_500, half_width: 700, points: 300
  barrier at: 125_000, lateral: 1_200, half_width: 1_000
  target at: 185_000, lateral: -1_800, half_width: 700, points: 400
  barrier at: 245_000, lateral: -1_200, half_width: 1_000
  repair at: 270_000, lateral: 0
  target at: 290_000, lateral: 1_500, half_width: 700, points: 400
  boost at: 330_000, lateral: 0, half_width: 1_800

  traffic at: 80_000, lateral: -3_000, speed: 260, weave: 1_000
  hostile at: 160_000, lateral: 2_000, speed: 280, weave: 2_000
  traffic at: 300_000, lateral: 0, speed: 350, weave: 1_500
end

# Longer, fast route: gentler curves, frequent boost opportunities.
track :relay_express, width: :medium do
  curve length: 160_000, turn: 30, bank: -20, pitch: 10
  straight length: 170_000, bank: 0, pitch: -7, sweep: 70, width: :big
  curve length: 170_000, turn: -45, bank: 24, pitch: 4, sweep: 90
  straight length: 150_000, bank: 0, pitch: 0, sweep: 0

  target at: 40_000, lateral: 0, half_width: 900
  boost at: 85_000, lateral: 0, half_width: 2_500
  target at: 160_000, lateral: 1_800, half_width: 900
  boost at: 235_000, lateral: -1_500, half_width: 1_900
  target at: 310_000, lateral: -1_200, half_width: 900
  barrier at: 390_000, lateral: -1_600, half_width: 900
  repair at: 440_000, lateral: 0
  boost at: 480_000, lateral: 1_500, half_width: 1_900
  target at: 535_000, lateral: 0, half_width: 900
  boost at: 590_000, lateral: 0, half_width: 2_500

  traffic at: 110_000, lateral: 0, speed: 420, weave: 3_000
  traffic at: 260_000, lateral: -7_000, speed: 440, weave: 2_000
  hostile at: 410_000, lateral: 5_000, speed: 350, weave: 2_000
  traffic at: 560_000, lateral: 4_500, speed: 490, weave: 2_500
end
