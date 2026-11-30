module Garnet::Vector
  class Path
    def self.ellipse_point(center : Point, radii : Point, rotation : Float64, angle : Float64) : Point
      x, y = radii[0]*::Math.cos(angle), radii[1]*::Math.sin(angle)
      c, s = ::Math.cos(rotation), ::Math.sin(rotation)
      {center[0] + c*x - s*y, center[1] + s*x + c*y}
    end

    private def flatten_arc(cmd : Command, tolerance : Float64, output : Array(Point))
      radius = {cmd.b[0], cmd.b[1]}.max
      # For an ellipse, |p''(theta)| <= max(rx, ry). Linear interpolation
      # therefore deviates by at most radius * step^2 / 8 from the curve.
      step = radius == 0 ? ::Math::PI/2 : {::Math.sqrt(8*tolerance/radius), ::Math::PI/2}.min
      count = (cmd.c[1].abs/step).ceil
      raise ArgumentError.new("Arc subdivision limit exceeded") unless count.finite? && count <= 4096 - output.size
      segments = {count.to_i, 1}.max
      (1..segments).each do |i|
        output << (i == segments && cmd.endpoint ? cmd.endpoint.not_nil! : Path.ellipse_point(cmd.a, cmd.b, cmd.rotation, cmd.c[0] + cmd.c[1]*i/segments))
      end
    end

    class Builder
      # Connect to a circular arc tangent to current->corner and corner->next.
      # The radius may extend the tangent points beyond either finite segment.
      def arc_to(x1 : Number, y1 : Number, x2 : Number, y2 : Number, radius : Number)
        ax, ay, bx, by, r = {x1, y1, x2, y2, radius}.map(&.to_f64)
        raise ArgumentError.new("Tangent arc requires finite points and nonnegative radius") unless {ax, ay, bx, by, r}.all?(&.finite?) && r >= 0
        unless initial = @current
          move_to(ax, ay)
          return
        end
        ux, uy = initial[0] - ax, initial[1] - ay
        vx, vy = bx - ax, by - ay
        ulen, vlen = ::Math.hypot(ux, uy), ::Math.hypot(vx, vy)
        raise ArgumentError.new("Tangent arc numeric range exceeded") unless ulen.finite? && vlen.finite?
        if r == 0 || ulen == 0 || vlen == 0
          line_to(ax, ay)
          return
        end
        ux /= ulen; uy /= ulen
        vx /= vlen; vy /= vlen
        cross = ux*vy - uy*vx
        if cross == 0
          line_to(ax, ay)
          return
        end
        dot = (ux*vx + uy*vy).clamp(-1.0, 1.0)
        # cot(theta/2), using the stable branch for each half of the circle.
        distance = r*(dot >= 0 ? (1 + dot)/cross.abs : cross.abs/(1 - dot))
        first = {ax + ux*distance, ay + uy*distance}
        last = {ax + vx*distance, ay + vy*distance}
        side = cross < 0 ? 1.0 : -1.0
        center = {first[0] + uy*r*side, first[1] - ux*r*side}
        angle = ::Math.atan2(first[1] - center[1], first[0] - center[0])
        sweep = side*(::Math::PI - ::Math.acos(dot))
        raise ArgumentError.new("Tangent arc numeric range exceeded") unless {first, last, center}.all? { |p| p.all?(&.finite?) }
        line_to(*first) unless initial == first
        append_arc(center, {r, r}, 0.0, angle, sweep, last)
      end

      # Canvas-style center parameterization. Angles and rotation are radians.
      # Positive angles sweep clockwise in the usual top-left coordinate system.
      def arc(x : Number, y : Number, radius : Number, start_angle : Number, end_angle : Number, counterclockwise : Bool = false)
        ellipse(x, y, radius, radius, 0, start_angle, end_angle, counterclockwise)
      end

      def ellipse(x : Number, y : Number, radius_x : Number, radius_y : Number, rotation : Number,
                  start_angle : Number, end_angle : Number, counterclockwise : Bool = false)
        cx, cy, rx, ry, phi, first, last = {x, y, radius_x, radius_y, rotation, start_angle, end_angle}.map(&.to_f64)
        raise ArgumentError.new("Ellipse parameters must be finite with nonnegative radii") unless {cx, cy, rx, ry, phi, first, last}.all?(&.finite?) && rx >= 0 && ry >= 0
        tau = 2*::Math::PI
        delta = last - first
        raise ArgumentError.new("Arc angle range exceeded") unless delta.finite?
        delta = if !counterclockwise && delta >= tau
                  tau
                elsif counterclockwise && delta <= -tau
                  -tau
                else
                  normalized = delta % tau
                  counterclockwise && normalized > 0 ? normalized - tau : normalized
                end
        first %= tau
        phi %= tau
        initial = Path.ellipse_point({cx, cy}, {rx, ry}, phi, first)
        if current = @current
          line_to(*initial) unless current == initial
        else
          move_to(*initial)
        end
        return if delta == 0
        endpoint = delta.abs == tau ? initial : Path.ellipse_point({cx, cy}, {rx, ry}, phi, first + delta)
        append_arc({cx, cy}, {rx, ry}, phi, first, delta, endpoint)
      end

      # SVG endpoint parameterization: rotation is in degrees, radii use their
      # absolute values, zero radii become a line, identical endpoints do nothing.
      def svg_arc_to(radius_x : Number, radius_y : Number, rotation_degrees : Number,
                     large_arc : Bool, sweep : Bool, x : Number, y : Number)
        initial = @current || raise ArgumentError.new("SVG arc requires move_to")
        rx, ry, degrees, ex, ey = {radius_x, radius_y, rotation_degrees, x, y}.map(&.to_f64)
        raise ArgumentError.new("SVG arc parameters must be finite") unless {rx, ry, degrees, ex, ey, initial[0], initial[1]}.all?(&.finite?)
        endpoint = {ex, ey}
        return if endpoint == initial
        rx, ry = rx.abs, ry.abs
        if rx == 0 || ry == 0
          line_to(ex, ey)
          return
        end
        phi = (degrees % 360)*::Math::PI/180
        cos, sin = ::Math.cos(phi), ::Math.sin(phi)
        dx, dy = (initial[0] - ex)/2, (initial[1] - ey)/2
        xp, yp = cos*dx + sin*dy, -sin*dx + cos*dy
        u, v = xp/rx, yp/ry
        lambda = u*u + v*v
        raise ArgumentError.new("SVG arc numeric range exceeded") unless lambda.finite? && lambda > 0
        if lambda > 1
          scale = ::Math.sqrt(lambda)
          rx *= scale; ry *= scale
          u /= scale; v /= scale
          lambda = 1.0
        end
        coefficient = ::Math.sqrt({0.0, (1 - lambda)/lambda}.max)
        coefficient = -coefficient if large_arc == sweep
        cxp, cyp = coefficient*rx*v, -coefficient*ry*u
        center = {cos*cxp - sin*cyp + (initial[0] + ex)/2, sin*cxp + cos*cyp + (initial[1] + ey)/2}
        ax, ay = (xp - cxp)/rx, (yp - cyp)/ry
        bx, by = (-xp - cxp)/rx, (-yp - cyp)/ry
        first = ::Math.atan2(ay, ax)
        delta = ::Math.atan2(ax*by - ay*bx, ax*bx + ay*by)
        delta -= 2*::Math::PI if !sweep && delta > 0
        delta += 2*::Math::PI if sweep && delta < 0
        append_arc(center, {rx, ry}, phi, first, delta, endpoint)
      end

      private def append_arc(center : Point, radii : Point, rotation : Float64, first : Float64, delta : Float64, endpoint : Point)
        raise ArgumentError.new("Arc numeric range exceeded") unless {center, radii, endpoint, {first, delta}}.all? { |p| p.all?(&.finite?) }
        @commands << Command.new(Verb::Arc, center, radii, {first, delta}, rotation, endpoint)
        @current = endpoint
      end
    end
  end
end
