module Garnet::Vector
  class Path
    private def bounds_point(p : Point, matrix) : Point
      {matrix[0, 0].to_f64*p[0] + matrix[0, 1].to_f64*p[1] + matrix[0, 3],
       matrix[1, 0].to_f64*p[0] + matrix[1, 1].to_f64*p[1] + matrix[1, 3]}
    end

    # Geometry-local min X/Y and max X/Y, excluding stroke expansion and isolated
    # moves. Curve extrema are analytic, independent of tessellation tolerance.
    def bounds(transform = Garnet::Math::Mat4.identity) : Tuple(Float64, Float64, Float64, Float64)?
      raise ArgumentError.new("Bounds require a finite affine transform") unless transform.to_a.all?(&.finite?) && transform[3, 0] == 0 && transform[3, 1] == 0 && transform[3, 3] == 1
      minimum = {Float64::INFINITY, Float64::INFINITY}
      maximum = {-Float64::INFINITY, -Float64::INFINITY}
      current = start = nil.as(Point?)
      @commands.each do |cmd|
        points = [] of Point
        a, b, c = bounds_point(cmd.a, transform), bounds_point(cmd.b, transform), bounds_point(cmd.c, transform)
        case cmd.verb
        when .move?
          current = start = a
        when .line?
          points << (current || a) << a
          current = a
        when .cubic?
          p = current || raise ArgumentError.new("Curve requires a starting point")
          points << p << c
          2.times do |axis|
            d0 = a[axis] - p[axis]
            d1 = b[axis] - a[axis]
            d2 = c[axis] - b[axis]
            qa, qb, qc = d0 - 2*d1 + d2, 2*(d1 - d0), d0
            roots = [] of Float64
            if qa == 0
              roots << -qc/qb unless qb == 0
            elsif (discriminant = qb*qb - 4*qa*qc) >= 0
              q = -0.5*(qb + (qb < 0 ? -1 : 1)*::Math.sqrt(discriminant))
              roots << q/qa
              roots << qc/q unless q == 0
            end
            roots.each do |t|
              next unless 0 < t < 1
              u = 1 - t
              points << {u**3*p[0] + 3*u*u*t*a[0] + 3*u*t*t*b[0] + t**3*c[0],
                         u**3*p[1] + 3*u*u*t*a[1] + 3*u*t*t*b[1] + t**3*c[1]}
            end
          end
          current = c
        when .arc?
          p = current || raise ArgumentError.new("Arc requires a starting point")
          first, sweep = cmd.c
          endpoint = bounds_point(cmd.endpoint || Path.ellipse_point(cmd.a, cmd.b, cmd.rotation, first + sweep), transform)
          points << p << endpoint
          cos, sin = ::Math.cos(cmd.rotation), ::Math.sin(cmd.rotation)
          ux, uy = cmd.b[0]*cos, cmd.b[0]*sin
          vx, vy = -cmd.b[1]*sin, cmd.b[1]*cos
          x = ::Math.atan2(transform[0, 0]*vx + transform[0, 1]*vy, transform[0, 0]*ux + transform[0, 1]*uy)
          y = ::Math.atan2(transform[1, 0]*vx + transform[1, 1]*vy, transform[1, 0]*ux + transform[1, 1]*uy)
          {x, x + ::Math::PI, y, y + ::Math::PI}.each do |angle|
            delta = (sweep < 0 ? first - angle : angle - first) % (2*::Math::PI)
            next unless delta <= sweep.abs
            points << bounds_point(Path.ellipse_point(cmd.a, cmd.b, cmd.rotation, angle), transform)
          end
          current = endpoint
        when .close?
          current = start
        end
        points.each do |p|
          raise ArgumentError.new("Path bounds numeric range exceeded") unless p.all?(&.finite?)
          minimum = { {minimum[0], p[0]}.min, {minimum[1], p[1]}.min }
          maximum = { {maximum[0], p[0]}.max, {maximum[1], p[1]}.max }
        end
      end
      minimum[0].finite? ? {minimum[0], minimum[1], maximum[0], maximum[1]} : nil
    end
  end
end
