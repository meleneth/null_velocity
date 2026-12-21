require "fileutils"
require "tempfile"

class Catalog
  attr_reader :entries
  def initialize
    @entries = {}
  end

  def entry(name, value)
    key = name.to_s
    raise ArgumentError, "invalid identifier" unless /\A[a-z][a-z0-9_]*\z/.match?(key)
    raise ArgumentError, "duplicate entry" if entries.key?(key)
    raise ArgumentError, "expected signed 32-bit integer" unless value.is_a?(Integer) && (-2147483648..2147483647).cover?(value)
    entries[key] = value
  end
end

abort "usage: generator INPUT OUTPUT" unless ARGV.length == 2
input, output = ARGV
catalog = Catalog.new
catalog.instance_eval(File.read(input), input, 1)
lines = ["#pragma once", "namespace generated::tracks {"]
catalog.entries.sort.each do |key, value|
  lines << "inline constexpr int #{key} = #{value};"
end
lines << "}"
bytes = lines.join("\n") + "\n"
# Avoid touching unchanged output; keep replacement atomic.
unless File.file?(output) && File.binread(output) == bytes
  FileUtils.mkdir_p(File.dirname(output))
  Tempfile.create("generated", File.dirname(output)) do |file|
    file.write(bytes)
    file.flush
    File.rename(file.path, output)
  end
end
