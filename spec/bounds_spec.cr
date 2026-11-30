require "spec"
require "../src/garnet-vector"

it "finds analytic path bounds without including unused moves or control points" do
  path = Garnet::Vector::Path.build do |p|
    p.move_to(-100, -100)
    p.move_to(0, 0)
    p.curve_to(0, 100, 20, 100, 20, 0)
  end
  path.bounds.should eq({0.0, 0.0, 20.0, 75.0})
  Garnet::Vector::Path.build { |p| p.move_to(3, 4) }.bounds.should be_nil
  Garnet::Vector::Path.build { |p| p.move_to(3, 4); p.line_to(8, 4) }.bounds.should eq({3.0, 4.0, 8.0, 4.0})
end

it "bounds rotated ellipses and partial arcs analytically" do
  path = Garnet::Vector::Path.build { |p| p.ellipse(10, 20, 8, 4, ::Math::PI/4, 0, 2*::Math::PI) }
  b = path.bounds.not_nil!
  b[0].should be_close(10 - ::Math.sqrt(40), 1e-9)
  b[3].should be_close(20 + ::Math.sqrt(40), 1e-9)
  half = Garnet::Vector::Path.build { |p| p.arc(0, 0, 10, 0, ::Math::PI) }.bounds.not_nil!
  half[0].should be_close(-10, 1e-9)
  half[1].should be_close(0, 1e-9)
  half[3].should be_close(10, 1e-9)
end

it "computes transformed curve extrema instead of transforming their bounding rectangles" do
  matrix = Garnet::Math::Mat4.identity.rotate_z((::Math::PI/4).to_f32).translate(3_f32, 0_f32)
  bounds = Garnet::Vector::Path.circle(0, 0, 10).bounds(matrix).not_nil!
  bounds[0].should be_close(3*::Math.sqrt(0.5) - 10, 0.00001)
  bounds[3].should be_close(3*::Math.sqrt(0.5) + 10, 0.00001)
  path = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.curve_to(0, 100, 20, 100, 20, 0) }
  bounds = path.bounds(Garnet::Math::Mat4.identity.scale(2_f32, -3_f32)).not_nil!
  bounds.should eq({0.0, -225.0, 40.0, 0.0})
end
