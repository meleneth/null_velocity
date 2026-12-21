require "fileutils"
require "tempfile"

class Catalog
  attr_reader :width, :segments, :features

  def initialize
    @segments = []
    @features = []
  end

  def track(name, width:, &block)
    raise ArgumentError, "exactly one course supported" if @width
    raise ArgumentError, "invalid track identifier" unless /\A[a-z][a-z0-9_]*\z/.match?(name.to_s)
    @width = integer(width, 4_000..40_000, "width")
    raise ArgumentError, "width must be even in millimeters" unless width.even?
    instance_eval(&block)
    raise ArgumentError, "track needs segments" if segments.empty?
    total = segments.sum(&:first)
    raise ArgumentError, "track exceeds 100 km" if total > 100_000_000
    previous = 0
    features.each do |kind, at, lateral, half_width|
      raise ArgumentError, "#{kind}: features must be strictly ordered and inside track" unless at > previous && at < total
      raise ArgumentError, "#{kind}: feature extends beyond course" unless lateral.abs + half_width <= width / 2
      previous = at
    end
  end

  def straight(length:, bank: 0, pitch: 0, sweep: 0)
    curve(length: length, turn: 0, bank: bank, pitch: pitch, sweep: sweep)
  end

  def curve(length:, turn:, bank:, pitch: 0, sweep: 0)
    length = integer(length, 10_000..500_000, "length")
    turn = integer(turn, -120..120, "turn")
    bank = integer(bank, -65..65, "bank")
    pitch = integer(pitch, -45..45, "pitch")
    sweep = integer(sweep, 0..360, "sweep")
    previous_pitch = segments.empty? ? 0 : segments.last.fetch(3)
    raise ArgumentError, "curve radius intersects road edge" unless Math.hypot(turn, pitch - previous_pitch) * Math::PI / 180 * width < 2 * length
    segments << [length, turn, bank, pitch, sweep]
  end

  def boost(at:, lateral:, half_width:)
    feature(:boost, at, lateral, half_width)
  end

  def barrier(at:, lateral:, half_width:)
    feature(:barrier, at, lateral, half_width)
  end

  private

  def feature(kind, at, lateral, half_width)
    features << [kind, integer(at, 1..100_000_000, "at"),
                 integer(lateral, -20_000..20_000, "lateral"),
                 integer(half_width, 1..20_000, "half_width")]
  end

  def integer(value, range, label)
    raise ArgumentError, "#{label} must be an integer in #{range}" unless value.is_a?(Integer) && range.cover?(value)
    value
  end
end

abort "usage: generator INPUT OUTPUT" unless ARGV.length == 2
input, output = ARGV
catalog = Catalog.new
catalog.instance_eval(File.read(input), input, 1)
abort "#{input}: missing track declaration" unless catalog.width

lines = ["#pragma once", "#include <array>", "namespace generated::tracks {",
         "inline constexpr int schema_version = 2;",
         "inline constexpr int width_mm = #{catalog.width};",
         "inline constexpr std::array<simulation::SegmentSpec, #{catalog.segments.size}> segments{{"]
catalog.segments.each { |row| lines << "  {#{row.join(', ')} }," }
lines << "}};"
lines << "inline constexpr std::array<simulation::Feature, #{catalog.features.size}> features{{"
catalog.features.each do |kind, *row|
  lines << "  {simulation::FeatureKind::#{kind}, #{row.join(', ')}},"
end
lines << "}};"
lines << "}"
bytes = lines.join("\n") + "\n"
unless File.file?(output) && File.binread(output) == bytes
  FileUtils.mkdir_p(File.dirname(output))
  Tempfile.create("generated", File.dirname(output)) do |file|
    file.write(bytes)
    file.flush
    File.rename(file.path, output)
  end
end
