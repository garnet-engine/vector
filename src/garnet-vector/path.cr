module Garnet::Vector
  alias Point = Tuple(Float64, Float64)
  enum FillRule
    NonZero
    EvenOdd
  end
  enum Verb
    Move
    Line
    Cubic
    Arc
    Close
  end
  record Command, verb : Verb, a : Point = {0.0, 0.0}, b : Point = {0.0, 0.0}, c : Point = {0.0, 0.0}, rotation : Float64 = 0.0, endpoint : Point? = nil

  class Path
    # Shared lock for immutable path caches. Using a class-level lock avoids
    # registering a Boehm GC finalizer (from `Thread::Mutex`) on every Path.
    @@cache_lock = Thread::Mutex.new

    @commands : Array(Command)
    @tessellations : Hash(Tuple(FillRule, Int32), Graphics::Mesh?)? = nil
    @outlines : Hash(Tuple(Stroke, Int32), Path)? = nil
    @stroke_meshes : Hash(Tuple(Stroke, Int32), Graphics::Mesh?)? = nil

    # Stroke outline at a power-of-two tolerance, cached like `tessellation`.
    def stroke_outline(style : Stroke, tolerance : Float64) : Path
      bucket = ::Math.log2(tolerance).floor.to_i.clamp(-30, 30)
      key = {style, bucket}
      @@cache_lock.synchronize do
        if outlines = @outlines
          if outline = outlines[key]?
            return outline
          end
        end
      end
      computed = style.outline(self, 2.0 ** bucket)
      @@cache_lock.synchronize do
        outlines = @outlines ||= {} of Tuple(Stroke, Int32) => Path
        outlines.clear if outlines.size >= 8
        outlines[key] ||= computed
      end
    end

    # Stroke triangulation at a power-of-two tolerance, using direct non-overlapping
    # mesh construction when possible and falling back to `stroke_outline` + `tessellation`.
    def stroke_mesh(style : Stroke, tolerance : Float64) : Graphics::Mesh?
      bucket = ::Math.log2(tolerance).floor.to_i.clamp(-30, 30)
      key = {style, bucket}
      @@cache_lock.synchronize do
        if meshes = @stroke_meshes
          return meshes[key] if meshes.has_key?(key)
        end
      end
      tol = 2.0 ** bucket
      computed = style.direct_mesh(self, tol) || stroke_outline(style, tol).tessellation(FillRule::NonZero, tol)
      @@cache_lock.synchronize do
        meshes = @stroke_meshes ||= {} of Tuple(Stroke, Int32) => Graphics::Mesh?
        meshes.clear if meshes.size >= 8
        meshes[key] = computed
      end
    end

    # Fill triangulation at a power-of-two tolerance no coarser than
    # *tolerance*, cached on this immutable path so repeated draws reuse the
    # same mesh streams (and their GPU uploads).
    def tessellation(rule : FillRule, tolerance : Float64) : Graphics::Mesh?
      bucket = ::Math.log2(tolerance).floor.to_i.clamp(-30, 30)
      key = {rule, bucket}
      @@cache_lock.synchronize do
        if tessellations = @tessellations
          return tessellations[key] if tessellations.has_key?(key)
        end
      end
      computed = Tessellator.mesh(self, rule, 2.0 ** bucket)
      @@cache_lock.synchronize do
        tessellations = @tessellations ||= {} of Tuple(FillRule, Int32) => Graphics::Mesh?
        tessellations.clear if tessellations.size >= 8
        tessellations[key] = computed
      end
    end

    def initialize(commands : Enumerable(Command))
      @commands = commands.to_a.dup
      @commands.each do |cmd|
        raise ArgumentError.new("Path coordinates must be finite") unless {cmd.a, cmd.b, cmd.c}.all? { |p| p.all?(&.finite?) }
        raise ArgumentError.new("Invalid arc parameters") unless cmd.rotation.finite? && (cmd.endpoint.nil? || cmd.endpoint.not_nil!.all?(&.finite?))
        if cmd.verb.arc?
          raise ArgumentError.new("Invalid arc extent") unless cmd.b.all? { |r| r >= 0 } && cmd.c[1].abs <= 2*::Math::PI
        end
      end
    end

    # Yields a builder and returns the path formed by the recorded commands.
    #
    # ```
    # path = Garnet::Vector::Path.build do |builder|
    #   builder.move_to(0, 0)
    #   builder.line_to(10, 5)
    # end
    # ```
    def self.build(&block : Builder ->) : Path
      builder = Builder.new
      yield builder
      builder.finish
    end

    def self.rect(x : Number, y : Number, width : Number, height : Number) : Path
      build { |b| b.rect(x, y, width, height) }
    end

    def self.circle(x : Number, y : Number, radius : Number) : Path
      build { |b| b.circle(x, y, radius) }
    end

    def self.round_rect(x : Number, y : Number, width : Number, height : Number, radius : Number) : Path
      build { |b| b.round_rect(x, y, width, height, radius) }
    end

    # Returns private, caller-owned contour arrays; curves remain in the resource.
    def contours(tolerance : Float64 = 0.1) : Array(Array(Point))
      raise ArgumentError.new("Tolerance must be positive and finite") unless tolerance.finite? && tolerance > 0
      result = [] of Array(Point)
      current = [] of Point
      @commands.each do |cmd|
        case cmd.verb
        when .move?
          result << current unless current.empty?
          current = [cmd.a]
        when .line?
          current << cmd.a
        when .cubic?
          raise ArgumentError.new("Curve requires a starting point") if current.empty?
          flatten(current.last, cmd.a, cmd.b, cmd.c, tolerance, current, 0)
        when .arc?
          raise ArgumentError.new("Arc requires a starting point") if current.empty?
          flatten_arc(cmd, tolerance, current)
        when .close?
          current << current.first unless current.empty? || current.last == current.first
          result << current unless current.empty?
          current = current.empty? ? [] of Point : [current.first]
        end
      end
      result << current if current.size > 1
      result
    end

    private def flatten(a, b, c, d, tolerance, output, depth)
      # Control points bound the deviation from the chord, including cusps.
      dx, dy = d[0] - a[0], d[1] - a[1]
      length = ::Math.sqrt(dx*dx + dy*dy)
      error = if length < 1e-12
                {distance(a, b), distance(a, c)}.max
              else
                {((b[0] - a[0])*dy - (b[1] - a[1])*dx).abs / length,
                 ((c[0] - a[0])*dy - (c[1] - a[1])*dx).abs / length,
                 (distance(a, b) + distance(b, c) + distance(c, d) - length) / 2}.max
              end
      if error <= tolerance
        output << d
      else
        raise ArgumentError.new("Curve subdivision limit exceeded") if depth >= 20 || output.size > 4096
        ab, bc, cd = midpoint(a, b), midpoint(b, c), midpoint(c, d)
        abc, bcd = midpoint(ab, bc), midpoint(bc, cd)
        center = midpoint(abc, bcd)
        flatten(a, ab, abc, center, tolerance, output, depth + 1)
        flatten(center, bcd, cd, d, tolerance, output, depth + 1)
      end
    end

    private def midpoint(a : Point, b : Point) : Point
      {(a[0] + b[0])/2, (a[1] + b[1])/2}
    end

    private def distance(a : Point, b : Point) : Float64
      ::Math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    end

    def contains?(x : Float64, y : Float64, rule = FillRule::NonZero) : Bool
      winding = 0
      contours.each do |points|
        points.size.times do |i|
          a, b = points[i], points[(i + 1) % points.size]
          if (a[1] <= y && b[1] > y) || (b[1] <= y && a[1] > y)
            crossing = a[0] + (y - a[1])*(b[0] - a[0])/(b[1] - a[1])
            winding += b[1] > a[1] ? 1 : -1 if crossing > x
          end
        end
      end
      rule.even_odd? ? winding.odd? : winding != 0
    end

    class Builder
      @commands = [] of Command
      @current : Point? = nil
      @start : Point? = nil

      def finish : Path
        Path.new(@commands)
      end

      def move_to(x : Number, y : Number)
        point = {x.to_f64, y.to_f64}
        @commands << Command.new(Verb::Move, point)
        @current = @start = point
      end

      def line_to(x : Number, y : Number)
        raise ArgumentError.new("Line requires move_to") unless @current
        point = {x.to_f64, y.to_f64}
        @commands << Command.new(Verb::Line, point)
        @current = point
      end

      def curve_to(x1 : Number, y1 : Number, x2 : Number, y2 : Number, x : Number, y : Number)
        raise ArgumentError.new("Curve requires move_to") unless @current
        @commands << Command.new(Verb::Cubic, {x1.to_f64, y1.to_f64}, {x2.to_f64, y2.to_f64}, {x.to_f64, y.to_f64})
        @current = {x.to_f64, y.to_f64}
      end

      def quadratic_to(cx : Number, cy : Number, x : Number, y : Number)
        p = @current || raise ArgumentError.new("Curve requires move_to")
        curve_to(p[0] + (cx - p[0])*2/3, p[1] + (cy - p[1])*2/3, x + (cx - x)*2/3, y + (cy - y)*2/3, x, y)
      end

      def close
        @commands << Command.new(Verb::Close)
        @current = @start
      end

      def rect(x : Number, y : Number, width : Number, height : Number)
        move_to(x, y); line_to(x + width, y); line_to(x + width, y + height); line_to(x, y + height); close
      end

      def circle(x : Number, y : Number, radius : Number)
        raise ArgumentError.new("Invalid circle radius") unless radius >= 0
        move_to(x + radius, y)
        arc(x, y, radius, 0, 2*::Math::PI)
        close
      end

      def round_rect(x : Number, y : Number, width : Number, height : Number, radius : Number)
        raise ArgumentError.new("Invalid rounded rectangle") unless width >= 0 && height >= 0 && radius >= 0
        r = {radius.to_f64, width.to_f64/2, height.to_f64/2}.min
        move_to(x + r, y); line_to(x + width - r, y)
        arc(x + width - r, y + r, r, -::Math::PI/2, 0)
        line_to(x + width, y + height - r)
        arc(x + width - r, y + height - r, r, 0, ::Math::PI/2)
        line_to(x + r, y + height)
        arc(x + r, y + height - r, r, ::Math::PI/2, ::Math::PI)
        line_to(x, y + r)
        arc(x + r, y + r, r, ::Math::PI, 3*::Math::PI/2)
        close
      end
    end
  end
end
