require "spec"
require "../src/garnet-vector"

alias V = Garnet::Vector
it "fills holes with even-odd winding and leaves published paths unchanged" do
  builder = V::Path::Builder.new
  builder.rect(0.0, 0.0, 10.0, 10.0)
  builder.rect(2.0, 2.0, 6.0, 6.0)
  path = builder.finish
  builder.rect(20.0, 20.0, 10.0, 10.0)
  path.contains?(1.0, 1.0, V::FillRule::EvenOdd).should be_true
  path.contains?(5.0, 5.0, V::FillRule::EvenOdd).should be_false
  path.contains?(5.0, 5.0, V::FillRule::NonZero).should be_true
  path.contains?(25.0, 25.0).should be_false
  shape = V::Shape.new(path, Garnet::Color::WHITE, rule: V::FillRule::EvenOdd)
  mesh = shape.mesh.not_nil!
  area = 0.0
  points = mesh.positions.to_a
  indices = mesh.indices.to_a
  indices.each_slice(3) do |tri|
    a, b, c = tri.map { |i| {points[2*i].to_f64, points[2*i + 1].to_f64} }
    area += ((b[0] - a[0])*(c[1] - a[1]) - (b[1] - a[1])*(c[0] - a[0])).abs / 2
  end
  area.should be_close(64.0, 0.001)
end

it "builds round strokes as one coverage region, including translucent overlaps" do
  path = V::Path.build { |p| p.move_to(2, 2); p.line_to(12, 2); p.line_to(12, 12) }
  stroke = V::Stroke.new(width: 4.0, cap: V::LineCap::Round, join: V::LineJoin::Round)
  outline = stroke.outline(path, 0.05)
  outline.contains?(1.0, 2.0).should be_true
  outline.contains?(12.0, 3.0).should be_true
  outline.contains?(20.0, 20.0).should be_false
end

it "subdivides curves and triangulates a self-intersecting contour" do
  curve = V::Path.build { |p| p.move_to(0, 0); p.curve_to(0, 10, 10, 10, 10, 0); p.close }
  curve.contours(0.01).first.size.should be > curve.contours(1.0).first.size
  crossing = V::Path.build { |p| p.move_to(0, 0); p.line_to(10, 10); p.line_to(0, 10); p.line_to(10, 0); p.close }
  V::Shape.new(crossing, Garnet::Color::WHITE).mesh.should_not be_nil
end

it "supports zero-length round and oriented square dashes without hanging on zero gaps" do
  path = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.line_to(20, 0) }
  dots = Garnet::Vector::Stroke.new(width: 4.0, cap: :round, dashes: [0.0, 10.0]).outline(path)
  dots.contains?(0.0, 1.0).should be_true
  dots.contains?(10.0, 1.0).should be_true
  dots.contains?(20.0, 1.0).should be_true
  dots.contains?(5.0, 0.0).should be_false
  Garnet::Vector::Stroke.new(width: 4.0, cap: :butt, dashes: [0.0, 10.0]).outline(path).contours.should be_empty
  solid = Garnet::Vector::Stroke.new(width: 4.0, dashes: [0.0, 0.0]).outline(path)
  solid.contains?(5.0, 1.0).should be_true
  diagonal = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.line_to(20, 20) }
  squares = Garnet::Vector::Stroke.new(width: 4.0, cap: :square, dashes: [0.0, 10.0]).outline(diagonal)
  squares.contains?(2.5, 0.0).should be_true
  squares.contains?(1.8, 1.8).should be_false
end

it "tessellates simple convex contours with a triangle fan and concave contours accurately" do
  tri_area = ->(mesh : Garnet::Graphics::Mesh) {
    points = mesh.positions.to_a
    indices = mesh.indices.to_a
    total = 0.0
    indices.each_slice(3) do |tri|
      a, b, c = tri.map { |i| {points[2 * i].to_f64, points[2 * i + 1].to_f64} }
      total += ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs / 2.0
    end
    total
  }

  # Simple convex rounded rectangle uses a direct N-2 triangle fan.
  rr = V::Path.build(&.round_rect(0.0, 0.0, 40.0, 20.0, 4.0))
  rr_mesh = rr.tessellation(V::FillRule::NonZero, 0.05).not_nil!
  vertex_count = rr_mesh.positions.size // 2
  rr_mesh.index_count.should eq((vertex_count - 2) * 3)
  contour = rr.contours(2.0 ** Math.log2(0.05).floor).first
  contour_area = 0.0
  contour.size.times do |i|
    a = contour[i]
    b = contour[(i + 1) % contour.size]
    contour_area += a[0] * b[1] - b[0] * a[1]
  end
  tri_area.call(rr_mesh).should be_close(contour_area.abs / 2.0, 0.01)

  # Reversed (CCW) convex quad also takes the direct fan path.
  ccw = V::Path.build do |p|
    p.move_to(0.0, 0.0)
    p.line_to(0.0, 10.0)
    p.line_to(12.0, 10.0)
    p.line_to(12.0, 0.0)
    p.close
  end
  ccw_mesh = V::Shape.new(ccw, Garnet::Color::WHITE).mesh.not_nil!
  ccw_mesh.index_count.should eq(6)
  tri_area.call(ccw_mesh).should be_close(120.0, 0.001)

  # Concave L-shape falls back to general scanbeam triangulation.
  l_shape = V::Path.build do |p|
    p.move_to(0.0, 0.0)
    p.line_to(10.0, 0.0)
    p.line_to(10.0, 4.0)
    p.line_to(4.0, 4.0)
    p.line_to(4.0, 10.0)
    p.line_to(0.0, 10.0)
    p.close
  end
  l_mesh = V::Shape.new(l_shape, Garnet::Color::WHITE).mesh.not_nil!
  tri_area.call(l_mesh).should be_close(64.0, 0.001)
end

it "triangulates straight segment and convex closed strokes directly without overlap" do
  tri_area = ->(mesh : Garnet::Graphics::Mesh) {
    points = mesh.positions.to_a
    indices = mesh.indices.to_a
    total = 0.0
    indices.each_slice(3) do |tri|
      a, b, c = tri.map { |i| {points[2 * i].to_f64, points[2 * i + 1].to_f64} }
      total += ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs / 2.0
    end
    total
  }

  # Single straight segment with butt and square caps -> 2 triangles.
  seg = V::Path.build { |p| p.move_to(0.0, 5.0); p.line_to(10.0, 5.0) }
  butt = V::Stroke.new(width: 2.0, cap: V::LineCap::Butt).direct_mesh(seg).not_nil!
  butt.index_count.should eq(6)
  tri_area.call(butt).should be_close(20.0, 0.001)
  square = V::Stroke.new(width: 2.0, cap: V::LineCap::Square).direct_mesh(seg).not_nil!
  square.index_count.should eq(6)
  tri_area.call(square).should be_close(24.0, 0.001)

  # Simple convex closed square (10x10) stroked width 2 -> outer 12x12 minus inner 8x8 = 80.
  box = V::Path.build(&.rect(0.0, 0.0, 10.0, 10.0))
  ring = V::Stroke.new(width: 2.0).direct_mesh(box).not_nil!
  ring.index_count.should eq(24)
  tri_area.call(ring).should be_close(80.0, 0.001)

  # Circle stroked via StrokedShape uses the non-overlapping annulus path.
  circle = V::Path.circle(10.0, 10.0, 8.0)
  circle_mesh = circle.stroke_mesh(V::Stroke.new(width: 2.0), 0.05).not_nil!
  expected_annulus = Math::PI * (9.0 * 9.0 - 7.0 * 7.0)
  tri_area.call(circle_mesh).should be_close(expected_annulus, 1.0)

  # Too-thick stroke where inner edges invert falls back cleanly to outline + scanbeam.
  V::Stroke.new(width: 20.0).direct_mesh(box).should be_nil
  box.stroke_mesh(V::Stroke.new(width: 20.0), 0.1).should_not be_nil
end

it "reuses the stroke mesh for repeated draws at the same tolerance" do
  path = V::Path.build(&.round_rect(0.0, 0.0, 120.0, 40.0, 6.0))
  stroked = V::StrokedShape.new(path, Garnet::Color::WHITE, V::Stroke.new(width: 1.5))
  meshes = [] of Garnet::Graphics::Mesh
  2.times { stroked.each_draw(0.1) { |draw| meshes << draw.mesh } }
  meshes.size.should eq(2)
  meshes[1].positions.should be(meshes[0].positions)
end
