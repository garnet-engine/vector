module Garnet::Vector
  enum LineCap
    Butt
    Round
    Square
  end
  enum LineJoin
    Miter
    Round
    Bevel
  end

  struct Stroke
    getter width : Float64, cap : LineCap, join : LineJoin, miter_limit : Float64, dash_offset : Float64
    getter? non_scaling : Bool
    @dashes : Array(Float64)

    def initialize(@width = 1.0, @cap = LineCap::Butt, @join = LineJoin::Miter, @miter_limit = 4.0, dashes = [] of Float64, @dash_offset = 0.0, @non_scaling = false)
      raise ArgumentError.new("Invalid stroke width/miter/dash offset") unless width.finite? && width > 0 && miter_limit.finite? && miter_limit >= 1 && dash_offset.finite?
      raise ArgumentError.new("Dash lengths must be nonnegative and finite") unless dashes.all? { |d| d.finite? && d >= 0 }
      @dashes = dashes.dup
      @dashes += @dashes if @dashes.size.odd?
      total = @dashes.sum
      raise ArgumentError.new("Dash period must be finite") unless total.finite?
      @dashes.clear if total == 0
    end

    def outline(path : Path, tolerance : Float64 = 0.1) : Path
      builder = Path::Builder.new
      path.contours(tolerance).each do |contour|
        points = [] of Point
        contour.each { |point| points << point if points.empty? || points.last != point }
        runs(points).each { |run| expand(run.points, builder, run.tangent) } if points.size > 1
      end
      builder.finish
    end

    private record Run, points : Array(Point), tangent : Point = {1.0, 0.0}

    private def runs(points : Array(Point)) : Array(Run)
      return [Run.new(points)] if @dashes.empty?
      index = 0
      offset = dash_offset % @dashes.sum
      while offset > 0 && offset >= @dashes[index]
        offset -= @dashes[index]
        index = (index + 1) % @dashes.size
      end
      remaining = @dashes[index] - offset
      result = [] of Run
      run = [] of Point
      tangent = {1.0, 0.0}
      points.each_cons(2) do |segment|
        a, b = segment[0], segment[1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = ::Math.sqrt(dx*dx + dy*dy)
        next if length < 1e-12
        tangent = {dx/length, dy/length}
        position = 0.0
        while position < length - 1e-12
          amount = {remaining, length - position}.min
          first = {a[0] + dx*position/length, a[1] + dy*position/length}
          last = {a[0] + dx*(position + amount)/length, a[1] + dy*(position + amount)/length}
          if index.even?
            run << first if run.empty?
            run << last unless run.last == last
          end
          position += amount
          remaining -= amount
          if remaining <= 1e-12
            result << Run.new(run, tangent) unless run.empty?
            run = [] of Point
            index = (index + 1) % @dashes.size
            remaining = @dashes[index]
          end
          raise ArgumentError.new("Stroke dash limit exceeded") if result.size > 4096
        end
      end
      result << Run.new(run, tangent) unless run.empty?
      # A zero on-dash at the final endpoint is still visible with a cap.
      while remaining == 0
        result << Run.new([points.last], tangent) if index.even?
        index = (index + 1) % @dashes.size
        remaining = @dashes[index]
      end
      merged = [] of Run
      result.each do |part|
        # Zero off-dashes do not interrupt a connected join.
        if !merged.empty? && merged.last.points.last == part.points.first
          merged.last.points.concat(part.points.skip(1))
        else
          merged << part
        end
      end
      if points.first == points.last && merged.size > 1 && merged.first.points.first == points.first && merged.last.points.last == points.last
        first = merged.shift
        merged.last.points.concat(first.points.skip(1))
      end
      merged
    end

    private def polygon(builder, points : Array(Point))
      area = points.each_with_index.sum { |p, i| q = points[(i + 1) % points.size]; p[0]*q[1] - q[0]*p[1] }
      points.reverse! if area < 0
      builder.move_to(*points.first)
      points.skip(1).each { |p| builder.line_to(*p) }
      builder.close
    end

    private def expand(points : Array(Point), builder, tangent : Point = {1.0, 0.0})
      if points.size == 1
        p = points.first
        if cap.round?
          builder.circle(*p, width/2)
        elsif cap.square?
          dx, dy = tangent[0]*width/2, tangent[1]*width/2
          polygon(builder, [{p[0] - dx - dy, p[1] - dy + dx}, {p[0] + dx - dy, p[1] + dy + dx},
                            {p[0] + dx + dy, p[1] + dy - dx}, {p[0] - dx + dy, p[1] - dy - dx}])
        end
        return
      end
      closed = points.first == points.last
      radius = width/2
      directions = [] of Point
      points.each_cons(2) do |pair|
        a, b = pair[0], pair[1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = ::Math.sqrt(dx*dx + dy*dy)
        directions << {dx/length, dy/length}
      end
      directions.each_with_index do |d, i|
        a, b = points[i], points[i + 1]
        if cap.square? && !closed
          a = {a[0] - d[0]*radius, a[1] - d[1]*radius} if i == 0
          b = {b[0] + d[0]*radius, b[1] + d[1]*radius} if i == directions.size - 1
        end
        nx, ny = -d[1]*radius, d[0]*radius
        polygon(builder, [{a[0] + nx, a[1] + ny}, {a[0] - nx, a[1] - ny}, {b[0] - nx, b[1] - ny}, {b[0] + nx, b[1] + ny}])
      end
      if cap.round? && !closed
        builder.circle(*points.first, radius)
        builder.circle(*points.last, radius)
      end
      first = closed ? 0 : 1
      (first...points.size - 1).each do |i|
        p = points[i]
        d0, d1 = directions[(i - 1) % directions.size], directions[i % directions.size]
        if join.round?
          builder.circle(*p, radius)
          next
        end
        cross = d0[0]*d1[1] - d0[1]*d1[0]
        next if cross.abs < 1e-12
        side = cross > 0 ? -1.0 : 1.0
        a = {p[0] - d0[1]*radius*side, p[1] + d0[0]*radius*side}
        b = {p[0] - d1[1]*radius*side, p[1] + d1[0]*radius*side}
        t = ((b[0] - a[0])*d1[1] - (b[1] - a[1])*d1[0])/cross
        m = {a[0] + d0[0]*t, a[1] + d0[1]*t}
        within_limit = (m[0] - p[0])**2 + (m[1] - p[1])**2 <= (radius*miter_limit)**2
        polygon(builder, join.miter? && within_limit ? [p, a, m, b] : [p, a, b])
      end
    end
  end

  class StrokedShape < Graphics::Primitive
    @cached_bucket : Int32? = nil
    @cached_shape : Shape? = nil

    def initialize(@path : Path, @paint : Garnet::Color | Graphics::Gradient | Graphics::ImagePattern, @style : Stroke)
    end

    def each_draw(&block : Graphics::Draw ->)
      each_draw(0.1, &block)
    end

    def each_draw(tolerance : Float64, &block : Graphics::Draw ->)
      bucket = ::Math.log2(tolerance).floor.to_i.clamp(-30, 30)
      shape = if @cached_bucket == bucket && (cached = @cached_shape)
                cached
              else
                built = Shape.new(@path.stroke_outline(@style, tolerance), @paint)
                @cached_bucket = bucket
                @cached_shape = built
                built
              end
      shape.each_draw(tolerance, &block)
    end

    def each_draw(tolerance : Float64, local_to_pixels : Garnet::Math::Mat4, &block : Graphics::Draw ->)
      unless @style.non_scaling?
        each_draw(tolerance, &block)
        return
      end
      m = local_to_pixels
      raise ArgumentError.new("Non-scaling strokes require a finite affine transform") unless m.to_a.all?(&.finite?) && m[3, 0] == 0 && m[3, 1] == 0 && m[3, 3] == 1
      a, b, c, d, e, f = {m[0, 0], m[1, 0], m[0, 1], m[1, 1], m[0, 3], m[1, 3]}.map(&.to_f64)
      determinant = a*d - b*c
      return if determinant == 0
      projected = Path.build do |builder|
        @path.contours(tolerance).each do |points|
          next if points.empty?
          first = points.first
          builder.move_to(a*first[0] + c*first[1] + e, b*first[0] + d*first[1] + f)
          points.skip(1).each { |p| builder.line_to(a*p[0] + c*p[1] + e, b*p[0] + d*p[1] + f) }
          builder.close if points.size > 1 && points.first == points.last
        end
      end
      Shape.new(@style.outline(projected, 0.1), @paint).each_draw(0.1) do |draw|
        positions = draw.mesh.positions.to_a
        positions.each_slice(2).with_index do |p, i|
          x, y = p[0].to_f64 - e, p[1].to_f64 - f
          positions[2*i] = ((d*x - c*y)/determinant).to_f32
          positions[2*i + 1] = ((a*y - b*x)/determinant).to_f32
        end
        mesh = Graphics::Mesh.new(Graphics::Stream(Float32).new(positions), draw.mesh.uvs, draw.mesh.indices)
        block.call(Graphics::Draw.new(mesh, draw.material))
      end
    end
  end
end

class Garnet::Graphics::Recorder
  def fill(path : Garnet::Vector::Path, paint : Garnet::Color | Garnet::Graphics::Gradient | Garnet::Graphics::ImagePattern, rule : Garnet::Vector::FillRule = Garnet::Vector::FillRule::NonZero)
    draw(Garnet::Vector::Shape.new(path, paint, rule))
  end

  def stroke(path : Garnet::Vector::Path, paint : Garnet::Color | Garnet::Graphics::Gradient | Garnet::Graphics::ImagePattern, style : Garnet::Vector::Stroke = Garnet::Vector::Stroke.new)
    draw(Garnet::Vector::StrokedShape.new(path, paint, style))
  end

  def clip(path : Garnet::Vector::Path, rule : Garnet::Vector::FillRule = Garnet::Vector::FillRule::NonZero, &)
    mask = Garnet::Graphics::Drawing.new([Garnet::Graphics::PrimitiveOp.new(Garnet::Vector::Shape.new(path, Garnet::Color::WHITE, rule), @transform).as(Garnet::Graphics::DrawingOp)])
    layer(mask: mask) { yield }
  end
end
