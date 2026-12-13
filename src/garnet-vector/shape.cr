module Garnet::Vector
  # Scanbeam triangulation preserves winding and self-intersections. Intersection
  # levels split trapezoids so no crossing is approximated across a scan band.
  module Tessellator
    extend self
    record Edge, a : Point, b : Point do
      def x(y : Float64) : Float64
        a[0] + (y - a[1])*(b[0] - a[0])/(b[1] - a[1])
      end

      def sign : Int32
        b[1] > a[1] ? 1 : -1
      end
    end

    # Fast path for a single simple convex polygon (rounded rectangles, pills,
    # circles, quads): emits a direct triangle fan in O(N) time with N vertices
    # and N-2 triangles instead of running the O(N^2) scanbeam tessellator.
    private def convex_fan(contour : Array(Point)) : Graphics::Mesh?
      return nil if contour.size < 3
      # Strip consecutive duplicate points (including the closing duplicate).
      pts = Array(Point).new(contour.size)
      contour.each do |pt|
        if pts.empty? || (pt[0] - pts.last[0]).abs > 1e-12 || (pt[1] - pts.last[1]).abs > 1e-12
          pts << pt
        end
      end
      while pts.size > 1 && (pts.last[0] - pts.first[0]).abs <= 1e-12 && (pts.last[1] - pts.first[1]).abs <= 1e-12
        pts.pop
      end
      n = pts.size
      return nil if n < 3

      # Verify convexity and simplicity: consistent cross-product sign and at
      # most 2 direction reversals along each axis (prevents winding > 1 stars).
      sign = 0
      x_flips = 0
      y_flips = 0
      prev_dx_sign = 0
      prev_dy_sign = 0
      first_dx_sign = 0
      first_dy_sign = 0
      i = 0
      while i < n
        a = pts[i]
        b = pts[i + 1 < n ? i + 1 : 0]
        c = pts[i + 2 < n ? i + 2 : i + 2 - n]
        dx1 = b[0] - a[0]
        dy1 = b[1] - a[1]
        dx2 = c[0] - b[0]
        dy2 = c[1] - b[1]
        cross = dx1 * dy2 - dy1 * dx2
        if cross > 1e-12
          return nil if sign < 0
          sign = 1
        elsif cross < -1e-12
          return nil if sign > 0
          sign = -1
        end
        dxs = dx1 > 1e-12 ? 1 : (dx1 < -1e-12 ? -1 : 0)
        if dxs != 0
          first_dx_sign = dxs if first_dx_sign == 0
          x_flips += 1 if prev_dx_sign != 0 && dxs != prev_dx_sign
          prev_dx_sign = dxs
        end
        dys = dy1 > 1e-12 ? 1 : (dy1 < -1e-12 ? -1 : 0)
        if dys != 0
          first_dy_sign = dys if first_dy_sign == 0
          y_flips += 1 if prev_dy_sign != 0 && dys != prev_dy_sign
          prev_dy_sign = dys
        end
        return nil if x_flips > 2 || y_flips > 2
        i += 1
      end
      x_flips += 1 if prev_dx_sign != 0 && first_dx_sign != 0 && prev_dx_sign != first_dx_sign
      y_flips += 1 if prev_dy_sign != 0 && first_dy_sign != 0 && prev_dy_sign != first_dy_sign
      return nil if sign == 0 || x_flips > 2 || y_flips > 2

      positions = Array(Float32).new(n * 2)
      pts.each do |pt|
        positions << pt[0].to_f32
        positions << pt[1].to_f32
      end
      indices = Array(UInt32).new((n - 2) * 3)
      k = 1_u32
      limit = (n - 1).to_u32
      while k < limit
        indices << 0_u32
        indices << k
        indices << k + 1_u32
        k += 1_u32
      end
      Graphics::Mesh.new(
        Graphics::Stream(Float32).new(positions),
        Graphics::Stream(Float32).new(Array(Float32).new(n * 2, 0_f32)),
        Graphics::Stream(UInt32).new(indices),
      )
    end

    def mesh(path : Path, rule : FillRule, tolerance : Float64) : Graphics::Mesh?
      contours = path.contours(tolerance)
      if contours.size == 1
        if fan = convex_fan(contours[0])
          return fan
        end
      end

      edges = [] of Edge
      contours.each do |points|
        count = points.size
        count.times do |i|
          a = points[i]
          b = points[i + 1 < count ? i + 1 : 0]
          edges << Edge.new(a, b) unless (a[1] - b[1]).abs < 1e-12
        end
      end
      return nil if edges.empty?
      raise ArgumentError.new("Path exceeds 4096 edges in the initial tessellator") if edges.size > 4096

      levels = Array(Float64).new(edges.size * 2)
      edges.each do |e|
        levels << e.a[1]
        levels << e.b[1]
      end
      edge_count = edges.size
      i = 0
      while i < edge_count
        e = edges[i]
        e_lo = e.a[1] < e.b[1] ? e.a[1] : e.b[1]
        e_hi = e.a[1] > e.b[1] ? e.a[1] : e.b[1]
        j = i + 1
        while j < edge_count
          f = edges[j]
          f_lo = f.a[1] < f.b[1] ? f.a[1] : f.b[1]
          f_hi = f.a[1] > f.b[1] ? f.a[1] : f.b[1]
          lo = e_lo > f_lo ? e_lo : f_lo
          hi = e_hi < f_hi ? e_hi : f_hi
          if hi > lo
            d0 = e.x(lo) - f.x(lo)
            d1 = e.x(hi) - f.x(hi)
            levels << lo + (hi - lo) * d0 / (d0 - d1) if d0 * d1 < 0
          end
          j += 1
        end
        i += 1
      end

      levels.sort!
      # Deduplicate sorted levels in-place (avoids Hash(Float64, Float64) allocation).
      write = 1
      read = 1
      while read < levels.size
        if levels[read] != levels[write - 1]
          levels[write] = levels[read]
          write += 1
        end
        read += 1
      end
      levels.truncate(0, write) if write < levels.size

      positions = [] of Float32
      indices = [] of UInt32
      active = [] of Edge
      band_idx = 0
      band_limit = levels.size - 1
      while band_idx < band_limit
        lo = levels[band_idx]
        hi = levels[band_idx + 1]
        mid = (lo + hi) * 0.5
        active.clear
        edges.each do |edge|
          e_lo = edge.a[1] < edge.b[1] ? edge.a[1] : edge.b[1]
          e_hi = edge.a[1] > edge.b[1] ? edge.a[1] : edge.b[1]
          active << edge if e_lo < mid && e_hi > mid
        end
        active.sort! { |ea, eb| ea.x(mid) <=> eb.x(mid) }
        winding = 0
        left = nil.as(Edge?)
        active.each do |edge|
          before = rule.even_odd? ? winding.odd? : winding != 0
          winding += edge.sign
          after = rule.even_odd? ? winding.odd? : winding != 0
          left = edge if !before && after
          if before && !after
            start = left.not_nil!
            if edge.x(mid) - start.x(mid) > 1e-10
              offset = (positions.size // 2).to_u32
              positions << start.x(lo).to_f32 << lo.to_f32
              positions << start.x(hi).to_f32 << hi.to_f32
              positions << edge.x(lo).to_f32 << lo.to_f32
              positions << edge.x(hi).to_f32 << hi.to_f32
              indices << offset << offset + 1_u32 << offset + 2_u32
              indices << offset + 2_u32 << offset + 1_u32 << offset + 3_u32
            end
          end
        end
        band_idx += 1
      end
      return nil if indices.empty?
      Graphics::Mesh.new(Graphics::Stream(Float32).new(positions), Graphics::Stream(Float32).new(Array(Float32).new(positions.size, 0_f32)), Graphics::Stream(UInt32).new(indices))
    end
  end

  class Shape < Graphics::Primitive
    getter path : Path
    getter paint : Garnet::Color | Graphics::Gradient | Graphics::ImagePattern
    getter rule : FillRule

    def initialize(@path, @paint, @rule = FillRule::NonZero)
    end

    def mesh(tolerance : Float64 = 0.1) : Graphics::Mesh?
      path.tessellation(rule, tolerance)
    end

    def each_draw(&block : Graphics::Draw ->)
      each_draw(0.1, &block)
    end

    def self.material(paint : Garnet::Color | Graphics::Gradient | Graphics::ImagePattern) : Graphics::Material
      if pattern = paint.as?(Graphics::ImagePattern)
        Graphics::Material.new(pattern)
      else
        Graphics::Material.new(Graphics::TextureRegion.new(Graphics::Drawing.white), tint: paint.as?(Garnet::Color) || Garnet::Color::WHITE, gradient: paint.as?(Graphics::Gradient))
      end
    end

    def each_draw(tolerance : Float64, &block : Graphics::Draw ->)
      if geometry = mesh(tolerance)
        block.call(Graphics::Draw.new(geometry, Shape.material(paint)))
      end
    end
  end
end
