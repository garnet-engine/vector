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

it "caches StrokedShape tessellations across repeated draws at the same tolerance" do
  path = V::Path.build(&.round_rect(0.0, 0.0, 120.0, 40.0, 6.0))
  stroked = V::StrokedShape.new(path, Garnet::Color::WHITE, V::Stroke.new(width: 1.5))
  first = nil.as(Garnet::Graphics::Draw?)
  second = nil.as(Garnet::Graphics::Draw?)
  stroked.each_draw(0.1) { |draw| first = draw }
  stroked.each_draw(0.1) { |draw| second = draw }
  first.should_not be_nil
  second.should_not be_nil
  second.not_nil!.mesh.positions.should be(first.not_nil!.mesh.positions)
end
