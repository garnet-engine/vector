module Garnet::Vector
  record PathSample, point : Point, tangent : Point

  # Immutable distance table retaining the analytic source segments.
  class ContourMeasure
    getter length : Float64
    getter? closed : Bool
    @segments : Array(MeasuredSegment)
    @distances : Array(Float64)

    def initialize(segments : Enumerable(MeasuredSegment), @closed : Bool)
      @segments = segments.select { |segment| segment.length > 0 }.to_a
      @distances = [0.0]
      @length = 0.0
      @segments.each do |segment|
        value = @length + segment.length
        raise ArgumentError.new("Path measurement numeric range exceeded") unless value.finite? && value > @length
        @length = value
        @distances << value
      end
      if closed? && !@segments.empty?
        raise ArgumentError.new("Closed measurement requires matching endpoints") unless @segments.first.segment.start == @segments.last.segment.point(1.0)
      end
    end

    def initialize(points : Enumerable(Point), closed : Bool)
      segments = [] of MeasuredSegment
      previous = nil.as(Point?)
      points.each do |point|
        raise ArgumentError.new("Measured coordinates must be finite") unless point.all?(&.finite?)
        if a = previous
          segments << MeasuredSegment.new(PathSegment.new(a, Command.new(Verb::Line, point)), 0.01, 1)
        end
        previous = point
      end
      initialize(segments, closed)
    end

    def segment_count : Int32
      @segments.sum(&.segment_count)
    end

    def sample(distance : Number) : PathSample?
      distance = distance.to_f64
      raise ArgumentError.new("Sample distance must be finite") unless distance.finite?
      return nil if length == 0
      distance = distance.clamp(0.0, length)
      lo, hi = 1, @distances.size
      while lo < hi
        mid = lo + (hi - lo)//2
        @distances[mid] <= distance ? (lo = mid + 1) : (hi = mid)
      end
      i = {lo - 1, @segments.size - 1}.min
      @segments[i].sample(distance - @distances[i])
    end

    protected def append_trim(output : Array(Command), first : Float64, last : Float64)
      return unless last > first && length > 0
      output << Command.new(Verb::Move, sample(first).not_nil!.point)
      @segments.each_with_index do |measured, i|
        a = (first - @distances[i]).clamp(0.0, measured.length)
        b = (last - @distances[i]).clamp(0.0, measured.length)
        next unless b > a
        output << measured.segment.portion(measured.parameter(a), measured.parameter(b)).command
      end
      output << Command.new(Verb::Close) if closed? && first == 0 && last == length
    end

    def trim(first : Number, last : Number) : Path
      a, b = first.to_f64, last.to_f64
      raise ArgumentError.new("Trim requires finite ordered distances") unless a.finite? && b.finite? && a <= b
      output = [] of Command
      append_trim(output, a.clamp(0.0, length), b.clamp(0.0, length))
      Path.new(output)
    end
  end

  class PathMeasure
    getter length : Float64, tolerance : Float64
    @contours : Array(ContourMeasure)

    def initialize(contours : Enumerable(ContourMeasure), @tolerance : Float64)
      raise ArgumentError.new("Tolerance must be positive and finite") unless tolerance.finite? && tolerance > 0
      @contours = contours.to_a.dup
      @length = 0.0
      @contours.each do |contour|
        next if contour.length == 0
        next_length = @length + contour.length
        raise ArgumentError.new("Path measurement numeric range exceeded") unless next_length.finite? && next_length > @length
        @length = next_length
      end
    end

    def contours : Array(ContourMeasure)
      @contours.dup
    end

    def sample(distance : Number) : PathSample?
      remaining = distance.to_f64
      raise ArgumentError.new("Sample distance must be finite") unless remaining.finite?
      return nil if length == 0
      remaining = remaining.clamp(0.0, length)
      last = nil.as(ContourMeasure?)
      @contours.each do |contour|
        next if contour.length == 0
        return contour.sample(remaining) if remaining < contour.length
        remaining -= contour.length
        last = contour
      end
      last.try { |contour| contour.sample(contour.length) }
    end

    def trim(first : Number, last : Number) : Path
      a, b = first.to_f64, last.to_f64
      raise ArgumentError.new("Trim requires finite ordered distances") unless a.finite? && b.finite? && a <= b
      a, b = a.clamp(0.0, length), b.clamp(0.0, length)
      output = [] of Command
      offset = 0.0
      @contours.each do |contour|
        contour.append_trim(output, (a - offset).clamp(0.0, contour.length), (b - offset).clamp(0.0, contour.length))
        offset += contour.length
      end
      Path.new(output)
    end
  end

  class Path
    def commands : Array(Command)
      @commands.dup
    end

    def measure(tolerance : Float64 = 0.01, max_segments : Int32 = 65_536) : PathMeasure
      raise ArgumentError.new("Measurement limits must be positive and finite") unless tolerance.finite? && tolerance > 0 && max_segments > 0
      measured = [] of ContourMeasure
      segments = [] of MeasuredSegment
      start = current = nil.as(Point?)
      count = 0
      finish = ->(closed : Bool) do
        unless segments.empty?
          contour = ContourMeasure.new(segments, closed)
          measured << contour if contour.length > 0
        end
        segments.clear
      end
      @commands.each do |cmd|
        if cmd.verb.move?
          finish.call(false)
          start = current = cmd.a
        elsif cmd.verb.close?
          if a = current
            b = start.not_nil!
            unless a == b
              segment = MeasuredSegment.new(PathSegment.new(a, Command.new(Verb::Line, b)), tolerance, {max_segments - count, 1}.max)
              count += segment.segment_count
              segments << segment
            end
          end
          finish.call(true)
          current = start
        else
          a = current || raise ArgumentError.new("Segment requires a starting point")
          segment = MeasuredSegment.new(PathSegment.new(a, cmd), tolerance, {max_segments - count, 1}.max)
          count += segment.segment_count
          segments << segment
          current = segment.segment.point(1.0)
        end
        raise ArgumentError.new("Path measurement segment limit exceeded") if count > max_segments
      end
      finish.call(false)
      PathMeasure.new(measured, tolerance)
    end
  end
end
