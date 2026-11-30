module Garnet::Vector
  # Analytic segment shared by measurement and path editing. The start point is
  # explicit so a segment is independent of the path builder's current state.
  struct PathSegment
    getter start : Point, command : Command

    def initialize(@start, @command)
      raise ArgumentError.new("Expected a line, cubic or arc segment") unless command.verb.line? || command.verb.cubic? || command.verb.arc?
    end

    def self.lerp(a : Point, b : Point, t : Float64) : Point
      {a[0]*(1 - t) + b[0]*t, a[1]*(1 - t) + b[1]*t}
    end

    def point(t : Float64) : Point
      return start if t == 0
      case command.verb
      when .line? then PathSegment.lerp(start, command.a, t)
      when .cubic?
        a = PathSegment.lerp(start, command.a, t)
        b = PathSegment.lerp(command.a, command.b, t)
        c = PathSegment.lerp(command.b, command.c, t)
        PathSegment.lerp(PathSegment.lerp(a, b, t), PathSegment.lerp(b, c, t), t)
      else
        return command.endpoint.not_nil! if t == 1 && command.endpoint
        Path.ellipse_point(command.a, command.b, command.rotation, command.c[0] + command.c[1]*t)
      end
    end

    def tangent(t : Float64) : Point
      case command.verb
      when .line? then {command.a[0] - start[0], command.a[1] - start[1]}
      when .cubic?
        u = 1 - t
        {3*(u*u*(command.a[0] - start[0]) + 2*u*t*(command.b[0] - command.a[0]) + t*t*(command.c[0] - command.b[0])),
         3*(u*u*(command.a[1] - start[1]) + 2*u*t*(command.b[1] - command.a[1]) + t*t*(command.c[1] - command.b[1]))}
      else
        angle = command.c[0] + command.c[1]*t
        x = -command.b[0]*::Math.sin(angle)*command.c[1]
        y = command.b[1]*::Math.cos(angle)*command.c[1]
        c, s = ::Math.cos(command.rotation), ::Math.sin(command.rotation)
        {c*x - s*y, s*x + c*y}
      end
    end

    def split(t : Float64) : Tuple(PathSegment, PathSegment)
      raise ArgumentError.new("Split parameter must be finite within 0..1") unless t.finite? && 0 <= t <= 1
      if command.verb.cubic?
        a = PathSegment.lerp(start, command.a, t)
        b = PathSegment.lerp(command.a, command.b, t)
        c = PathSegment.lerp(command.b, command.c, t)
        d, e = PathSegment.lerp(a, b, t), PathSegment.lerp(b, c, t)
        p = PathSegment.lerp(d, e, t)
        {PathSegment.new(start, Command.new(Verb::Cubic, a, d, p)), PathSegment.new(p, Command.new(Verb::Cubic, e, c, command.c))}
      else
        {portion(0.0, t), portion(t, 1.0)}
      end
    end

    def portion(first : Float64, last : Float64) : PathSegment
      raise ArgumentError.new("Segment interval must be finite and ordered within 0..1") unless first.finite? && last.finite? && 0 <= first <= last <= 1
      return self if first == 0 && last == 1
      cmd = case command.verb
            when .line? then Command.new(Verb::Line, point(last))
            when .arc?  then Command.new(Verb::Arc, command.a, command.b, {command.c[0] + command.c[1]*first, command.c[1]*(last - first)}, command.rotation, point(last))
            else
              return PathSegment.new(point(first), Command.new(Verb::Cubic, point(first), point(first), point(first))) if first == last
              left = last == 1 ? self : split(last)[0]
              return first == 0 ? left : left.split(first/last)[1]
            end
      PathSegment.new(point(first), cmd)
    end
  end

  # Immutable mapping from approximate arc distance to analytic parameters.
  class MeasuredSegment
    getter segment : PathSegment, length : Float64
    @parameters = [0.0]
    @distances = [0.0]

    def initialize(@segment, tolerance : Float64, max_segments : Int32)
      raise ArgumentError.new("Measurement limits must be positive and finite") unless tolerance.finite? && tolerance > 0 && max_segments > 0
      @length = 0.0
      subdivide(segment, 0.0, 1.0, tolerance, max_segments, 0)
    end

    def segment_count
      @parameters.size - 1
    end

    private def subdivide(part, first, last, tolerance, limit, depth)
      a, b = part.start, part.point(1.0)
      cmd = part.command
      error = case cmd.verb
              when .line? then 0.0
              when .cubic?
                p, q = PathSegment.lerp(a, b, 1.0/3), PathSegment.lerp(a, b, 2.0/3)
                {::Math.hypot(cmd.a[0] - p[0], cmd.a[1] - p[1]), ::Math.hypot(cmd.b[0] - q[0], cmd.b[1] - q[1])}.max
              else {cmd.b[0], cmd.b[1]}.max*cmd.c[1]**2/8
              end
      raise ArgumentError.new("Path measurement numeric range exceeded") unless error.finite?
      if error > tolerance
        raise ArgumentError.new("Path measurement subdivision limit exceeded") if depth >= 30
        left, right = part.split(0.5)
        mid = (first + last)/2
        subdivide(left, first, mid, tolerance, limit, depth + 1)
        subdivide(right, mid, last, tolerance, limit, depth + 1)
      else
        raise ArgumentError.new("Path measurement segment limit exceeded") if segment_count >= limit
        distance = cmd.verb.arc? && cmd.b[0] == cmd.b[1] ? cmd.b[0]*cmd.c[1].abs : ::Math.hypot(b[0] - a[0], b[1] - a[1])
        next_length = @length + distance
        raise ArgumentError.new("Path measurement numeric range exceeded") unless next_length.finite?
        if distance > 0
          raise ArgumentError.new("Path measurement numeric range exceeded") unless next_length > @length
          @length = next_length
          @parameters << last
          @distances << @length
        else
          @parameters[-1] = last
        end
      end
    end

    def parameter(distance : Float64) : Float64
      return 0.0 if distance <= 0 || length == 0
      return 1.0 if distance >= length
      lo, hi = 1, @distances.size - 1
      while lo < hi
        mid = lo + (hi - lo)//2
        @distances[mid] <= distance ? (lo = mid + 1) : (hi = mid)
      end
      f = (distance - @distances[lo - 1])/(@distances[lo] - @distances[lo - 1])
      @parameters[lo - 1]*(1 - f) + @parameters[lo]*f
    end

    def sample(distance : Float64) : PathSample
      t = parameter(distance)
      direction = segment.tangent(t)
      norm = ::Math.hypot(*direction)
      if norm == 0
        i = @parameters.index { |p| p > t } || @parameters.size - 1
        a, b = segment.point(@parameters[i - 1]), segment.point(@parameters[i])
        direction = {b[0] - a[0], b[1] - a[1]}
        norm = ::Math.hypot(*direction)
      end
      raise ArgumentError.new("Path tangent numeric range exceeded") unless norm.finite? && norm > 0
      PathSample.new(segment.point(t), {direction[0]/norm, direction[1]/norm})
    end
  end
end
