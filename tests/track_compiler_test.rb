require "open3"
require "rbconfig"
require "tmpdir"

generator = File.expand_path("../tools/generate_tracks.rb", __dir__)
course = File.expand_path("../content/tracks.rb", __dir__)

def run_generator(generator, source, output, *options)
  Open3.capture3(RbConfig.ruby, generator, source, output, *options)
end

Dir.mktmpdir("null-velocity-track-tests") do |dir|
  output = File.join(dir, "tracks.hpp")
  _, stderr, status = run_generator(generator, course, output)
  abort stderr unless status.success?
  bytes = File.binread(output)
  abort "incorrect schema" unless bytes.include?("schema_version = 7")
  abort "incorrect segment catalog" unless bytes.include?("SegmentSpec, 16>")
  abort "incorrect vehicle catalog" unless bytes.include?("VehicleSpec, 17>")
  abort "incorrect route catalog" unless bytes.include?("RouteSpec, 7>")
  abort "incorrect feature catalog" unless bytes.include?("Feature, 37>")
  _, stderr, status = run_generator(generator, course, output)
  abort stderr unless status.success? && bytes == File.binread(output)

  abort "missing checkpoint catalog" unless bytes.include?("Checkpoint, 4>")
  invalid = {
    "checkpoint seconds" => "track(:bad) { straight length: 100000; checkpoint at: 30000, seconds: 0 }",
    "checkpoint order" => "track(:bad) { straight length: 100000; checkpoint at: 30000, seconds: 5; checkpoint at: 20000, seconds: 5 }",
    "checkpoint distance" => "track(:bad) { straight length: 100000; checkpoint at: 100000, seconds: 5 }",
    "missing fork target" => "track(:root, width: 16000) { straight length: 100000; fork left: :a, right: :b }",
    "unreachable route" => "track(:root, width: 16000) { straight length: 100000 }; track(:other, width: 8000) { straight length: 100000 }",
    "invalid child widths" => "track(:root, width: 16000) { straight length: 100000; fork left: :a, right: :b }; track(:a, width: 10000) { curve length: 100000, turn: -30, bank: 0 }; track(:b, width: 8000) { curve length: 100000, turn: 30, bank: 0 }",
    "target points" => "track(:bad, width: 16000) { straight length: 100000; target at: 30000, lateral: 0, half_width: 500, points: -1 }",
    "empty track" => "track(:bad, width: 16000) {}",
    "invalid dimensions" => "track(:bad, width: 0) { straight length: 100000 }",
    "curve radius" => "track(:bad, width: 16000) { curve length: 10000, turn: 120, bank: 0 }",
    "pitch" => "track(:bad, width: 16000) { straight length: 100000, pitch: 50 }",
    "sweep" => "track(:bad, width: 16000) { straight length: 100000, sweep: 361 }",
    "odd width" => "track(:bad, width: 16001) { straight length: 100000 }",
    "bank" => "track(:bad, width: 16000) { straight length: 100000, bank: 80 }",
    "feature width" => "track(:bad, width: 16000) { straight length: 100000; boost at: 20000, lateral: 7900, half_width: 500 }",
    "feature order" => "track(:bad, width: 16000) { straight length: 100000; boost at: 30000, lateral: 0, half_width: 500; barrier at: 20000, lateral: 0, half_width: 500 }",
    "feature distance" => "track(:bad, width: 16000) { straight length: 100000; boost at: 100000, lateral: 0, half_width: 500 }"
  }
  invalid.each do |label, source|
    path = File.join(dir, "invalid.rb")
    File.write(path, source)
    _, _, status = run_generator(generator, path, output)
    abort "accepted #{label}" if status.success?
    abort "invalid input overwrote valid output" unless File.binread(output) == bytes
  end
  handling = File.expand_path("../content/handling.rb", __dir__)
  handling_output = File.join(dir, "handling.hpp")
  _, stderr, status = run_generator(generator, handling, handling_output, "handling")
  abort stderr unless status.success?
  abort "incorrect handling namespace" unless File.read(handling_output).include?("namespace generated::handling")
  _, _, status = run_generator(generator, handling, handling_output, "invalid-namespace")
  abort "accepted invalid namespace" if status.success?
  puts "track compiler: valid fixture, repeatability, #{invalid.size} rejection cases"
end
