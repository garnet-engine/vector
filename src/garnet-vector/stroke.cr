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

    # Direct O(N) non-overlapping triangulation for common strokes (single
    # straight segments and simple convex closed rings with miter joins),
    # returning `nil` when general outline + scanbeam union is required.
    def direct_mesh(path : Path, tolerance : Float64 = 0.1) : Graphics::Mesh?
      return nil unless @dashes.empty?
      contours = path.contours(tolerance)
      return nil unless contours.size == 1
      contour = contours[0]
      return nil if contour.size < 2

      pts = Array(Point).new(contour.size)
      contour.each do |pt|
        pts << pt if pts.empty? || pts.last != pt
      end
      return nil if pts.size < 2

      radius = @width * 0.5
      if pts.size == 2 && !@cap.round?
        a, b = pts[0], pts[1]
        dx = b[0] - a[0]
        dy = b[1] - a[1]
        len = ::Math.sqrt(dx * dx + dy * dy)
        return nil if len < 1e-12
        ux = dx / len
        uy = dy / len
        if @cap.square?
          a = {a[0] - ux * radius, a[1] - uy * radius}
          b = {b[0] + ux * radius, b[1] + uy * radius}
        end
        nx = -uy * radius
        ny = ux * radius
        positions = [
          (a[0] + nx).to_f32, (a[1] + ny).to_f32,
          (a[0] - nx).to_f32, (a[1] - ny).to_f32,
          (b[0] - nx).to_f32, (b[1] - ny).to_f32,
          (b[0] + nx).to_f32, (b[1] + ny).to_f32,
        ]
        uvs = Array(Float32).new(8, 0_f32)
        indices = [0_u32, 1_u32, 2_u32, 0_u32, 2_u32, 3_u32]
        return Graphics::Mesh.new(
          Graphics::Stream(Float32).new(positions),
          Graphics::Stream(Float32).new(uvs),
          Graphics::Stream(UInt32).new(indices),
        )
      end

      return nil unless @join.miter? && pts.size >= 4 && pts.first == pts.last
      n = pts.size - 1
      return nil if n < 3

      # Verify simple convexity and collect unit edge directions.
      dirs = Array(Point).new(n)
      i = 0
      while i < n
        a = pts[i]
        b = pts[i + 1]
        dx = b[0] - a[0]
        dy = b[1] - a[1]
        len = ::Math.sqrt(dx * dx + dy * dy)
        return nil if len < 1e-12
        dirs << {dx / len, dy / len}
        i += 1
      end

      sign = 0.0
      x_flips = 0
      y_flips = 0
      prev_dx = 0.0
      prev_dy = 0.0
      i = 0
      while i < n
        d0 = dirs[i == 0 ? n - 1 : i - 1]
        d1 = dirs[i]
        cross = d0[0] * d1[1] - d0[1] * d1[0]
        if cross.abs > 1e-12
          if sign == 0.0
            sign = cross
          elsif sign * cross < 0.0
            return nil
          end
        end
        dx = d1[0]
        dy = d1[1]
        if dx.abs > 1e-12
          x_flips += 1 if prev_dx != 0.0 && prev_dx * dx < 0.0
          prev_dx = dx
        end
        if dy.abs > 1e-12
          y_flips += 1 if prev_dy != 0.0 && prev_dy * dy < 0.0
          prev_dy = dy
        end
        return nil if x_flips > 2 || y_flips > 2
        i += 1
      end
      return nil if sign == 0.0

      orient = sign > 0.0 ? 1.0 : -1.0
      miter_limit_sq = @miter_limit * @miter_limit
      outer = Array(Point).new(n)
      inner = Array(Point).new(n)
      i = 0
      while i < n
        d0 = dirs[i == 0 ? n - 1 : i - 1]
        d1 = dirs[i]
        n0x, n0y = orient * d0[1], -orient * d0[0]
        n1x, n1y = orient * d1[1], -orient * d1[0]
        denom = 1.0 + n0x * n1x + n0y * n1y
        return nil if denom <= 1e-6 || (2.0 / denom) > miter_limit_sq
        scale = radius / denom
        ox = (n0x + n1x) * scale
        oy = (n0y + n1y) * scale
        p = pts[i]
        outer << {p[0] + ox, p[1] + oy}
        inner << {p[0] - ox, p[1] - oy}
        i += 1
      end

      # Ensure no inner edge flipped or collapsed (would self-intersect).
      i = 0
      while i < n
        j = i + 1 < n ? i + 1 : 0
        ie_x = inner[j][0] - inner[i][0]
        ie_y = inner[j][1] - inner[i][1]
        d = dirs[i]
        return nil if ie_x * d[0] + ie_y * d[1] <= 1e-6
        i += 1
      end

      positions = Array(Float32).new(n * 4)
      i = 0
      while i < n
        positions << outer[i][0].to_f32
        positions << outer[i][1].to_f32
        positions << inner[i][0].to_f32
        positions << inner[i][1].to_f32
        i += 1
      end
      indices = Array(UInt32).new(n * 6)
      i = 0
      while i < n
        j = i + 1 < n ? i + 1 : 0
        o0 = (i * 2).to_u32
        i0 = o0 + 1_u32
        o1 = (j * 2).to_u32
        i1 = o1 + 1_u32
        indices << o0 << i0 << o1
        indices << o1 << i0 << i1
        i += 1
      end
      Graphics::Mesh.new(
        Graphics::Stream(Float32).new(positions),
        Graphics::Stream(Float32).new(Array(Float32).new(n * 4, 0_f32)),
        Graphics::Stream(UInt32).new(indices),
      )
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
    def initialize(@path : Path, @paint : Garnet::Color | Graphics::Gradient | Graphics::ImagePattern, @style : Stroke)
    end

    def each_draw(&block : Graphics::Draw ->)
      each_draw(0.1, &block)
    end

    def each_draw(tolerance : Float64, &block : Graphics::Draw ->)
      if mesh = @path.stroke_mesh(@style, tolerance)
        block.call(Graphics::Draw.new(mesh, Shape.material(@paint)))
      end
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
