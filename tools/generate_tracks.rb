require "fileutils"
require "tempfile"

class RouteBuilder
  attr_reader :name, :width, :segments, :features, :children

  def initialize(name, width)
    @name = name
    @width = integer(width, 4_000..40_000, "width")
    raise ArgumentError, "width must be even in millimeters" unless width.even?
    @segments = []
    @features = []
    @children = []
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

  def boost(at:, lateral:, half_width:, points: 75)
    feature(:boost, at, lateral, half_width, points)
  end

  def barrier(at:, lateral:, half_width:, points: 100)
    feature(:barrier, at, lateral, half_width, points)
  end

  def target(at:, lateral:, half_width:, points: 250)
    feature(:target, at, lateral, half_width, points)
  end

  def fork(left:, right:)
    raise ArgumentError, "duplicate fork" unless children.empty?
    @children = [left.to_s, right.to_s]
    raise ArgumentError, "fork branches must be distinct" if children.uniq.size != 2
  end

  def length
    segments.sum(&:first)
  end

  def validate!
    raise ArgumentError, "#{name}: track needs segments" if segments.empty?
    raise ArgumentError, "#{name}: track exceeds 100 km" if length > 100_000_000
    previous = 0
    features.each do |kind, at, lateral, half_width, _points|
      raise ArgumentError, "#{kind}: features must be strictly ordered and inside track" unless at > previous && at < length
      raise ArgumentError, "#{kind}: feature extends beyond course" unless lateral.abs + half_width <= width / 2
      previous = at
    end
    unless children.empty?
      _, _, bank, pitch, sweep = segments.last
      raise ArgumentError, "#{name}: fork needs a flat, open exit" unless [bank, pitch, sweep] == [0, 0, 0]
      raise ArgumentError, "#{name}: fork needs two equal child widths" unless width >= 8_000 && (width % 4).zero?
    end
  end

  private

  def feature(kind, at, lateral, half_width, points)
    features << [kind, integer(at, 1..100_000_000, "at"),
                 integer(lateral, -20_000..20_000, "lateral"),
                 integer(half_width, 1..20_000, "half_width"), integer(points, 0..10_000, "points")]
  end

  def integer(value, range, label)
    raise ArgumentError, "#{label} must be an integer in #{range}" unless value.is_a?(Integer) && range.cover?(value)
    value
  end
end

class Catalog
  attr_reader :routes

  def initialize
    @routes = []
  end

  def track(name, width:, &block)
    name = name.to_s
    raise ArgumentError, "invalid track identifier" unless /\A[a-z][a-z0-9_]*\z/.match?(name)
    raise ArgumentError, "duplicate track #{name}" if routes.any? { |route| route.name == name }
    route = RouteBuilder.new(name, width)
    route.instance_eval(&block)
    route.validate!
    routes << route
  end

  def validate!
    raise ArgumentError, "missing track declaration" if routes.empty?
    raise ArgumentError, "too many routes" if routes.size > 256
    raise ArgumentError, "too many course features" if routes.sum { |route| route.features.size } > 1024
    parents = {}
    starts = { routes.first.name => 0 }
    routes.each_with_index do |route, index|
      raise ArgumentError, "unreachable route #{route.name}" unless starts.key?(route.name)
      finish = starts.fetch(route.name) + route.length
      raise ArgumentError, "course path exceeds 100 km" if finish > 100_000_000
      route.children.each_with_index do |name, side|
        child_index = routes.index { |candidate| candidate.name == name }
        raise ArgumentError, "missing or backward route #{name}" unless child_index && child_index > index
        raise ArgumentError, "multiple parents of #{name}" if parents.key?(name)
        child = routes.fetch(child_index)
        raise ArgumentError, "#{name}: child width must equal half of parent" unless child.width * 2 == route.width
        turn = child.segments.first.fetch(1)
        raise ArgumentError, "#{name}: child must first turn away from seam" unless (side.zero? ? turn.negative? : turn.positive?)
        parents[name] = route.name
        starts[name] = finish
      end
    end
  end
end

abort "usage: generator INPUT OUTPUT" unless ARGV.length == 2
input, output = ARGV
catalog = Catalog.new
catalog.instance_eval(File.read(input), input, 1)
catalog.validate!

lines = ["#pragma once", "#include <array>", "namespace generated::tracks {",
         "inline constexpr int schema_version = 4;"]
catalog.routes.each_with_index do |route, index|
  lines << "inline constexpr std::array<simulation::SegmentSpec, #{route.segments.size}> segments_#{index}{{"
  route.segments.each { |row| lines << "  {#{row.join(', ')} }," }
  lines << "}};"
  lines << "inline constexpr std::array<simulation::Feature, #{route.features.size}> features_#{index}{{"
  route.features.each do |kind, *row|
    lines << "  {simulation::FeatureKind::#{kind}, #{row.join(', ')}},"
  end
  lines << "}};"
end
lines << "inline constexpr std::array<simulation::RouteSpec, #{catalog.routes.size}> routes{{"
catalog.routes.each_with_index do |route, index|
  children = route.children.map { |name| catalog.routes.index { |child| child.name == name } }
  left, right = children.empty? ? [-1, -1] : children
  lines << "  {\"#{route.name}\", #{route.width}, segments_#{index}, features_#{index}, #{left}, #{right}},"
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
