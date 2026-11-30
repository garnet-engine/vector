module Garnet::Vector
  class Path
    # Correspondence is explicit: matching command counts and kinds. Arc angles
    # must match so interpolated endpoints remain on the interpolated ellipse.
    def morph(other : Path, amount : Number) : Path
      t = amount.to_f64
      raise ArgumentError.new("Morph amount must be finite within 0..1") unless t.finite? && 0 <= t <= 1
      target = other.commands
      raise ArgumentError.new("Morph requires matching command topology") unless target.size == @commands.size
      result = @commands.map_with_index do |a, i|
        b = target[i]
        raise ArgumentError.new("Morph requires matching command topology") unless a.verb == b.verb
        if a.verb.arc?
          raise ArgumentError.new("Arc morph requires matching angles and sweep") unless a.rotation == b.rotation && a.c == b.c && a.endpoint.nil? == b.endpoint.nil?
        end
        endpoint = a.endpoint.try { |p| PathSegment.lerp(p, b.endpoint.not_nil!, t) }
        Command.new(a.verb, PathSegment.lerp(a.a, b.a, t), PathSegment.lerp(a.b, b.b, t), PathSegment.lerp(a.c, b.c, t), a.rotation, endpoint)
      end
      Path.new(result)
    end

    def reverse : Path
      result = [] of Command
      segments = [] of PathSegment
      start = current = nil.as(Point?)
      finish = ->(closed : Bool) do
        if !segments.empty?
          result << Command.new(Verb::Move, segments.last.point(1.0))
          segments.reverse_each do |segment|
            cmd = segment.command
            result << case cmd.verb
            when .line?  then Command.new(Verb::Line, segment.start)
            when .cubic? then Command.new(Verb::Cubic, cmd.b, cmd.a, segment.start)
            else              Command.new(Verb::Arc, cmd.a, cmd.b, {cmd.c[0] + cmd.c[1], -cmd.c[1]}, cmd.rotation, segment.start)
            end
          end
          result << Command.new(Verb::Close) if closed
        elsif point = start
          result << Command.new(Verb::Move, point)
          result << Command.new(Verb::Close) if closed
        end
        segments.clear
      end
      @commands.each do |cmd|
        if cmd.verb.move?
          finish.call(false)
          start = current = cmd.a
        elsif cmd.verb.close?
          next unless start
          if point = current
            segments << PathSegment.new(point, Command.new(Verb::Line, start.not_nil!)) unless point == start
          end
          finish.call(true)
          current = start
          start = nil
        else
          point = current || raise ArgumentError.new("Segment requires a starting point")
          start ||= point
          segment = PathSegment.new(point, cmd)
          segments << segment
          current = segment.point(1.0)
        end
      end
      finish.call(false)
      Path.new(result)
    end
  end
end
