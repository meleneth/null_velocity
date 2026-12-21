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
  straight length: 220_000, width: :medium
  curve length: 300_000, turn: -38, bank: 34, pitch: 18, sweep: 150, width: :big
  straight length: 210_000, bank: 12, pitch: -15, sweep: 360, width: :medium
  curve length: 320_000, turn: 64, bank: -42, pitch: 12, sweep: 360
  curve length: 260_000, turn: -44, bank: 30, pitch: -8, sweep: 180, width: :big
  straight length: 260_000, pitch: 0, sweep: 0, width: :medium
  curve length: 240_000, turn: 18, bank: -18, pitch: 10, sweep: 100, width: :big
  straight length: 240_000, bank: 0, pitch: 0, sweep: 0, width: :big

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
  repair at: 1_620_000, lateral: 0
  target at: 1_700_000, lateral: 4_000, half_width: 1_400
  boost at: 1_780_000, lateral: -5_000, half_width: 3_000
  barrier at: 1_900_000, lateral: -3_000, half_width: 2_300
  target at: 2_020_000, lateral: 6_500, half_width: 1_600
  repair at: 2_150_000, lateral: 0
  boost at: 2_240_000, lateral: 4_500, half_width: 3_200
  target at: 2_360_000, lateral: -7_000, half_width: 1_350
  barrier at: 2_460_000, lateral: 0, half_width: 2_000
  boost at: 2_550_000, lateral: -3_000, half_width: 3_000
  target at: 2_650_000, lateral: 5_000, half_width: 1_600, points: 400
  repair at: 2_750_000, lateral: 0
  target at: 2_850_000, lateral: -5_000, half_width: 1_500
  barrier at: 2_960_000, lateral: 5_000, half_width: 2_000
  boost at: 3_060_000, lateral: 0, half_width: 3_000
  target at: 3_180_000, lateral: 8_000, half_width: 1_500
  repair at: 3_260_000, lateral: 0
  boost at: 3_380_000, lateral: -5_000, half_width: 3_000

  traffic at: 45_000, lateral: -4_500, speed: 240, half_width: 1_850, weave: 500
  hostile at: 115_000, lateral: 3_500, speed: 250, half_width: 1_300, weave: 700
  traffic at: 150_000, lateral: 0, speed: 350, weave: 2_000
  traffic at: 290_000, lateral: -6_500, speed: 420, weave: 1_500
  hostile at: 430_000, lateral: 4_000, speed: 300, weave: 1_500
  traffic at: 620_000, lateral: 4_500, speed: 380, weave: 2_000
  hostile at: 830_000, lateral: -5_000, speed: 330, weave: 2_000
  traffic at: 1_030_000, lateral: 0, speed: 420, weave: 3_000
  hostile at: 1_230_000, lateral: 6_000, speed: 360, weave: 2_000
  traffic at: 1_410_000, lateral: -7_500, speed: 480, weave: 2_000

  traffic at: 1_660_000, lateral: -3_000, speed: 360, half_width: 1_800, weave: 2_000
  hostile at: 1_850_000, lateral: 4_500, speed: 280, half_width: 1_400, weave: 2_000
  traffic at: 2_120_000, lateral: -6_500, speed: 410, half_width: 1_700, weave: 2_500
  hostile at: 2_340_000, lateral: 3_000, speed: 350, half_width: 1_300, weave: 2_400
  traffic at: 2_570_000, lateral: 0, speed: 410, half_width: 1_800, weave: 3_000
  hostile at: 2_780_000, lateral: -5_000, speed: 340, half_width: 1_300, weave: 2_000
  traffic at: 3_110_000, lateral: 8_000, speed: 440, half_width: 1_800, weave: 3_000

  fork left: :cinder_cut, right: :relay_express

  checkpoint at: 900_000, seconds: 10
  checkpoint at: 1_800_000, seconds: 10
  checkpoint at: 2_700_000, seconds: 10
  checkpoint at: 3_500_000, seconds: 10
end


# Short, technical route: tighter corners and staggered barriers.
track :cinder_cut, width: :medium, theme: :furnace do
  curve length: 100_000, turn: -48, bank: 32, pitch: -12, sweep: 90
  curve length: 120_000, turn: 64, bank: -42, pitch: 16, sweep: 160, width: :small
  curve length: 100_000, turn: -35, bank: 28, pitch: 0, sweep: 80
  straight length: 100_000, bank: 0, pitch: 0, sweep: 0, width: :medium
  curve length: 220_000, turn: -45, bank: 38, pitch: -20, sweep: 150
  curve length: 240_000, turn: 35, bank: -36, pitch: 15, sweep: 360, width: :medium
  straight length: 200_000, bank: 20, pitch: -10, sweep: 360
  curve length: 180_000, turn: 30, bank: -30, pitch: 8, sweep: 100, width: :small
  curve length: 220_000, turn: -40, bank: 32, pitch: 0, sweep: 0, width: :big
  straight length: 180_000, bank: 0, pitch: 0, sweep: 0, width: :big

  target at: 30_000, lateral: 0, half_width: 700, points: 300
  boost at: 65_000, lateral: -1_800, half_width: 900
  target at: 95_000, lateral: 1_500, half_width: 700, points: 300
  barrier at: 125_000, lateral: 1_200, half_width: 1_000
  target at: 185_000, lateral: -1_800, half_width: 700, points: 400
  barrier at: 245_000, lateral: -1_200, half_width: 1_000
  repair at: 270_000, lateral: 0
  target at: 290_000, lateral: 1_500, half_width: 700, points: 400
  boost at: 330_000, lateral: 0, half_width: 1_800

  repair at: 460_000, lateral: 0
  target at: 550_000, lateral: 4_000, half_width: 1_400
  barrier at: 660_000, lateral: -2_000, half_width: 1_800
  boost at: 750_000, lateral: -4_000, half_width: 2_500
  target at: 870_000, lateral: 3_000, half_width: 1_400
  repair at: 970_000, lateral: 0
  barrier at: 1_070_000, lateral: 2_000, half_width: 1_500
  target at: 1_160_000, lateral: -3_000, half_width: 1_200
  boost at: 1_260_000, lateral: 0, half_width: 3_000
  repair at: 1_380_000, lateral: 0

  traffic at: 80_000, lateral: -3_000, speed: 260, weave: 1_000
  hostile at: 160_000, lateral: 2_000, speed: 280, weave: 2_000
  traffic at: 300_000, lateral: 0, speed: 350, weave: 1_500
  hostile at: 470_000, lateral: 3_000, speed: 260, half_width: 1_300, weave: 1_900
  traffic at: 720_000, lateral: 0, speed: 340, half_width: 1_700, weave: 2_500
  hostile at: 960_000, lateral: -3_000, speed: 330, half_width: 1_300, weave: 1_500
  traffic at: 1_230_000, lateral: 4_000, speed: 410, half_width: 1_600, weave: 2_000

  fork left: :furnace_drop, right: :copper_spine

  checkpoint at: 800_000, seconds: 9
  checkpoint at: 1_500_000, seconds: 9
end

# Longer, fast route: gentler curves, frequent boost opportunities.
track :relay_express, width: :medium, theme: :sky do
  curve length: 160_000, turn: 30, bank: -20, pitch: 10
  straight length: 170_000, bank: 0, pitch: -7, sweep: 70, width: :big
  curve length: 170_000, turn: -45, bank: 24, pitch: 4, sweep: 90
  straight length: 150_000, bank: 0, pitch: 0, sweep: 0
  curve length: 260_000, turn: 48, bank: -26, pitch: 15, sweep: 0
  straight length: 300_000, pitch: -12, sweep: 80, width: :big
  curve length: 250_000, turn: 24, bank: -26, pitch: 8, sweep: 180, width: :medium
  curve length: 280_000, turn: -32, bank: 27, pitch: -8, sweep: 0, width: :big
  straight length: 240_000, bank: 0, pitch: 7, sweep: 0
  straight length: 220_000, bank: 0, pitch: 0, sweep: 0, width: :big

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

  repair at: 710_000, lateral: 0
  target at: 800_000, lateral: -5_000, half_width: 1_400
  boost at: 910_000, lateral: 5_000, half_width: 3_000
  barrier at: 1_020_000, lateral: 4_000, half_width: 2_000
  boost at: 1_130_000, lateral: 0, half_width: 3_500
  repair at: 1_250_000, lateral: 0
  target at: 1_360_000, lateral: -5_000, half_width: 1_500
  boost at: 1_480_000, lateral: -4_000, half_width: 3_000
  target at: 1_590_000, lateral: 3_000, half_width: 1_700
  boost at: 1_710_000, lateral: 0, half_width: 3_500
  repair at: 1_820_000, lateral: 0
  boost at: 1_950_000, lateral: 4_000, half_width: 3_000

  traffic at: 110_000, lateral: 0, speed: 420, weave: 3_000
  traffic at: 260_000, lateral: -7_000, speed: 440, weave: 2_000
  hostile at: 410_000, lateral: 5_000, speed: 350, weave: 2_000
  traffic at: 560_000, lateral: 4_500, speed: 490, weave: 2_500
  traffic at: 740_000, lateral: 0, speed: 380, half_width: 1_900, weave: 4_000
  hostile at: 1_040_000, lateral: 6_000, speed: 340, half_width: 1_300, weave: 3_000
  traffic at: 1_350_000, lateral: -4_000, speed: 420, half_width: 1_800, weave: 2_000
  hostile at: 1_640_000, lateral: 2_500, speed: 320, half_width: 1_400, weave: 3_000
  traffic at: 1_910_000, lateral: 8_000, speed: 450, half_width: 1_900, weave: 2_000

  fork left: :prism_vault, right: :skyline_rush

  checkpoint at: 800_000, seconds: 9
  checkpoint at: 1_600_000, seconds: 9
  checkpoint at: 2_100_000, seconds: 7
end


track :furnace_drop, width: :medium, theme: :furnace do
  curve length: 200_000, turn: -40, bank: 35, pitch: -25, sweep: 180, width: :medium
  curve length: 240_000, turn: 45, bank: -40, pitch: -12, sweep: 360
  curve length: 230_000, turn: -30, bank: 20, pitch: 15, sweep: 180
  straight length: 180_000, bank: 0, pitch: 0, sweep: 0, width: :medium

  boost at: 55_000, lateral: 0, half_width: 3_000
  target at: 160_000, lateral: 3_000, half_width: 1_400, points: 350
  barrier at: 265_000, lateral: -2_000, half_width: 1_800
  repair at: 370_000, lateral: 0
  target at: 475_000, lateral: -3_000, half_width: 1_400, points: 350
  barrier at: 580_000, lateral: 2_000, half_width: 1_800
  boost at: 685_000, lateral: 0, half_width: 3_000

  traffic at: 90_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500
  hostile at: 325_000, lateral: 3_500, speed: 300, half_width: 1300, weave: 1_500
  traffic at: 560_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500
  hostile at: 795_000, lateral: 3_500, speed: 300, half_width: 1300, weave: 1_500

  checkpoint at: 450_000, seconds: 6
end


track :copper_spine, width: :medium, theme: :copper do
  curve length: 250_000, turn: 32, bank: -35, pitch: 18, sweep: 100
  curve length: 300_000, turn: -48, bank: 42, pitch: -10, sweep: 180, width: :small
  curve length: 280_000, turn: 30, bank: -26, pitch: 8, sweep: 40, width: :medium
  straight length: 220_000, bank: 0, pitch: 0, sweep: 0, width: :big

  boost at: 55_000, lateral: 0, half_width: 3_000
  target at: 160_000, lateral: 3_000, half_width: 1_400, points: 350
  barrier at: 265_000, lateral: -2_000, half_width: 1_800
  repair at: 370_000, lateral: 0
  target at: 475_000, lateral: -3_000, half_width: 1_400, points: 350
  barrier at: 580_000, lateral: 2_000, half_width: 1_800
  boost at: 685_000, lateral: 0, half_width: 3_000
  target at: 790_000, lateral: 3_000, half_width: 1_400, points: 350
  repair at: 895_000, lateral: 0

  traffic at: 90_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500
  hostile at: 325_000, lateral: 3_500, speed: 300, half_width: 1300, weave: 1_500
  traffic at: 560_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500
  hostile at: 795_000, lateral: 3_500, speed: 300, half_width: 1300, weave: 1_500

  checkpoint at: 550_000, seconds: 6
end


track :prism_vault, width: :medium, theme: :prism do
  curve length: 250_000, turn: -34, bank: 30, pitch: 12, sweep: 360
  curve length: 300_000, turn: 55, bank: -40, pitch: 18, sweep: 360
  curve length: 300_000, turn: -38, bank: 32, pitch: -16, sweep: 240, width: :big
  straight length: 250_000, bank: 0, pitch: 0, sweep: 0

  boost at: 55_000, lateral: 0, half_width: 3_000
  target at: 160_000, lateral: 3_000, half_width: 1_400, points: 350
  barrier at: 265_000, lateral: -2_000, half_width: 1_800
  repair at: 370_000, lateral: 0
  target at: 475_000, lateral: -3_000, half_width: 1_400, points: 350
  barrier at: 580_000, lateral: 2_000, half_width: 1_800
  boost at: 685_000, lateral: 0, half_width: 3_000
  target at: 790_000, lateral: 3_000, half_width: 1_400, points: 350
  repair at: 895_000, lateral: 0
  boost at: 1_000_000, lateral: 0, half_width: 3_000

  traffic at: 90_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500
  hostile at: 325_000, lateral: 3_500, speed: 300, half_width: 1300, weave: 1_500
  traffic at: 560_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500
  hostile at: 795_000, lateral: 3_500, speed: 300, half_width: 1300, weave: 1_500
  traffic at: 1_030_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500

  checkpoint at: 600_000, seconds: 6
end


track :skyline_rush, width: :medium, theme: :sky do
  curve length: 300_000, turn: 40, bank: -24, pitch: 22, width: :big
  straight length: 350_000, pitch: -18, sweep: 0
  curve length: 320_000, turn: -55, bank: 36, pitch: 10, sweep: 90, width: :big
  straight length: 280_000, bank: 0, pitch: 0, sweep: 0

  boost at: 55_000, lateral: 0, half_width: 3_000
  target at: 160_000, lateral: 3_000, half_width: 1_400, points: 350
  barrier at: 265_000, lateral: -2_000, half_width: 1_800
  repair at: 370_000, lateral: 0
  target at: 475_000, lateral: -3_000, half_width: 1_400, points: 350
  barrier at: 580_000, lateral: 2_000, half_width: 1_800
  boost at: 685_000, lateral: 0, half_width: 3_000
  target at: 790_000, lateral: 3_000, half_width: 1_400, points: 350
  repair at: 895_000, lateral: 0
  boost at: 1_000_000, lateral: 0, half_width: 3_000
  target at: 1_105_000, lateral: -3_000, half_width: 1_400, points: 350

  traffic at: 90_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500
  hostile at: 325_000, lateral: 3_500, speed: 300, half_width: 1300, weave: 1_500
  traffic at: 560_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500
  hostile at: 795_000, lateral: 3_500, speed: 300, half_width: 1300, weave: 1_500
  traffic at: 1_030_000, lateral: -3_000, speed: 390, half_width: 1800, weave: 1_500

  checkpoint at: 650_000, seconds: 6
end
