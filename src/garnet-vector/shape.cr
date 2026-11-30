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

    def mesh(path : Path, rule : FillRule, tolerance : Float64) : Graphics::Mesh?
      edges = [] of Edge
      path.contours(tolerance).each do |points|
        points.size.times do |i|
          a, b = points[i], points[(i + 1) % points.size]
          edges << Edge.new(a, b) unless (a[1] - b[1]).abs < 1e-12
        end
      end
      raise ArgumentError.new("Path exceeds 4096 edges in the initial tessellator") if edges.size > 4096
      levels = edges.flat_map { |e| [e.a[1], e.b[1]] }
      edges.each_with_index do |e, i|
        edges.each_with_index do |f, j|
          next unless j > i
          lo = { {e.a[1], e.b[1]}.min, {f.a[1], f.b[1]}.min }.max
          hi = { {e.a[1], e.b[1]}.max, {f.a[1], f.b[1]}.max }.min
          next unless hi > lo
          d0, d1 = e.x(lo) - f.x(lo), e.x(hi) - f.x(hi)
          levels << lo + (hi - lo)*d0/(d0 - d1) if d0*d1 < 0
        end
      end
      levels.sort!.uniq!
      positions = [] of Float32
      indices = [] of UInt32
      levels.each_cons(2) do |band|
        lo, hi = band[0], band[1]
        mid = (lo + hi)/2
        active = edges.select { |e| {e.a[1], e.b[1]}.min < mid && {e.a[1], e.b[1]}.max > mid }.sort_by { |e| e.x(mid) }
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
              offset = (positions.size//2).to_u32
              positions.concat([start.x(lo).to_f32, lo.to_f32, start.x(hi).to_f32, hi.to_f32, edge.x(lo).to_f32, lo.to_f32, edge.x(hi).to_f32, hi.to_f32])
              indices.concat([offset, offset + 1, offset + 2, offset + 2, offset + 1, offset + 3])
            end
          end
        end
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

    def each_draw(tolerance : Float64, &block : Graphics::Draw ->)
      if geometry = mesh(tolerance)
        material = if pattern = paint.as?(Graphics::ImagePattern)
                     Graphics::Material.new(pattern)
                   else
                     Graphics::Material.new(Graphics::TextureRegion.new(Graphics::Drawing.white), tint: paint.as?(Garnet::Color) || Garnet::Color::WHITE, gradient: paint.as?(Graphics::Gradient))
                   end
        block.call(Graphics::Draw.new(geometry, material))
      end
    end
  end
end
