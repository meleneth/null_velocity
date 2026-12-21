require "open3"
require "rbconfig"
require "tmpdir"

generator = File.expand_path("../tools/generate_tracks.rb", __dir__)
course = File.expand_path("../content/tracks.rb", __dir__)

def run_generator(generator, source, output)
  Open3.capture3(RbConfig.ruby, generator, source, output)
end

Dir.mktmpdir("null-velocity-track-tests") do |dir|
  output = File.join(dir, "tracks.hpp")
  _, stderr, status = run_generator(generator, course, output)
  abort stderr unless status.success?
  bytes = File.binread(output)
  abort "incorrect schema" unless bytes.include?("schema_version = 2")
  abort "incorrect segment catalog" unless bytes.include?("SegmentSpec, 8>")
  abort "incorrect feature catalog" unless bytes.include?("Feature, 8>")
  _, stderr, status = run_generator(generator, course, output)
  abort stderr unless status.success? && bytes == File.binread(output)

  invalid = {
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
  puts "track compiler: valid fixture, repeatability, #{invalid.size} rejection cases"
end
