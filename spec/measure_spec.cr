require "spec"
require "../src/garnet-vector"

it "measures disconnected contours without charging for moves or zero-length edges" do
  path = Garnet::Vector::Path.build do |p|
    p.move_to(0, 0); p.line_to(3, 0); p.line_to(3, 4); p.line_to(3, 4)
    p.move_to(20, 10); p.line_to(25, 10)
  end
  measure = path.measure
  measure.length.should eq(12.0)
  measure.contours.size.should eq(2)
  measure.sample(3).not_nil!.point.should eq({3.0, 0.0})
  measure.sample(3).not_nil!.tangent.should eq({0.0, 1.0})
  measure.sample(7).not_nil!.point.should eq({20.0, 10.0})
  measure.sample(-1).not_nil!.point.should eq({0.0, 0.0})
  measure.sample(20).not_nil!.point.should eq({25.0, 10.0})
  measure.contours.clear
  measure.contours.size.should eq(2)
  cut = measure.trim(2, 9).contours
  cut.should eq([[{2.0, 0.0}, {3.0, 0.0}, {3.0, 4.0}], [{20.0, 10.0}, {22.0, 10.0}]])
end

it "measures curves to a requested flattening tolerance" do
  path = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.curve_to(0, 1, 1, 1, 1, 0) }
  measure = path.measure(tolerance: 0.00001)
  measure.length.should be_close(2, 0.0001)
  midpoint = measure.sample(measure.length/2).not_nil!
  midpoint.point[0].should be_close(0.5, 0.0001)
  midpoint.point[1].should be_close(0.75, 0.0001)
  midpoint.tangent[0].should be > 0.999
  measure.trim(0, measure.length/2).contours.last.last[0].should be_close(0.5, 0.0001)
  circle = Garnet::Vector::Path.circle(0, 0, 10).measure(tolerance: 0.001)
  circle.length.should be_close(20*::Math::PI, 0.003)
end

it "preserves complete closed contours while partial trims remain open" do
  measure = Garnet::Vector::Path.rect(0, 0, 10, 10).measure
  measure.length.should eq(40)
  measure.contours.first.closed?.should be_true
  measure.trim(0, 40).measure.contours.first.closed?.should be_true
  measure.trim(5, 35).measure.contours.first.closed?.should be_false
  measure.trim(5, 35).contours.first.first.should eq({5.0, 0.0})
  measure.trim(5, 35).contours.first.last.should eq({0.0, 5.0})
end

it "handles empty paths and validates measurement limits and distances" do
  empty = Garnet::Vector::Path.build { |p| p.move_to(2, 3); p.line_to(2, 3) }.measure
  empty.length.should eq(0)
  empty.sample(0).should be_nil
  empty.trim(0, 0).contours.should be_empty
  path = Garnet::Vector::Path.rect(0, 0, 10, 10)
  expect_raises(ArgumentError) { path.measure(tolerance: 0.0) }
  expect_raises(ArgumentError) { path.measure(max_segments: 0) }
  expect_raises(ArgumentError, "limit") { path.measure(max_segments: 3) }
  measure = path.measure
  expect_raises(ArgumentError) { measure.sample(Float64::NAN) }
  expect_raises(ArgumentError) { measure.trim(4, 2) }
  expect_raises(ArgumentError) { measure.trim(0, Float64::INFINITY) }
end

it "keeps tangents normalized when cumulative distances lose low bits" do
  path = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.line_to(1e16, 0); p.line_to(1e16, 3) }
  measure = path.measure
  measure.sample(measure.length).not_nil!.tangent.should eq({0.0, 1.0})
end

it "keeps post-close segments separate and rejects unrepresentable distance increments" do
  path = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.line_to(4, 0); p.close; p.line_to(0, 3) }
  measured = path.measure
  measured.contours.map(&.closed?).should eq([true, false])
  measured.length.should eq(11)
  first = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.line_to(1e16, 0) }.measure.contours.first
  tiny = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.line_to(0.1, 0) }.measure.contours.first
  expect_raises(ArgumentError, "numeric range") { Garnet::Vector::PathMeasure.new([first, tiny], 0.01) }
end

it "retains cubic and elliptical commands in trims and samples analytic tangents" do
  path = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.curve_to(0, 10, 10, 10, 10, 0) }
  measurement = path.measure(tolerance: 0.01)
  half = measurement.trim(0, measurement.length/2)
  half.commands.count(&.verb.cubic?).should eq(1)
  half.commands.count(&.verb.line?).should eq(0)
  middle = measurement.sample(measurement.length/2).not_nil!
  middle.point[0].should be_close(5, 0.0001)
  middle.point[1].should be_close(7.5, 0.0001)
  middle.tangent[1].should be_close(0, 0.0001)
  arc = Garnet::Vector::Path.circle(0, 0, 10).measure
  arc.trim(arc.length*0.1, arc.length*0.6).commands.count(&.verb.arc?).should eq(1)
end

it "maps distance to nonuniform cubic parameters and retains immutable commands" do
  path = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.curve_to(0, 0, 0, 0, 8, 0) }
  m = path.measure(tolerance: 0.00001)
  m.sample(4).not_nil!.point[0].should be_close(4, 0.0001)
  m.trim(4, 8).commands.first.a[0].should be_close(4, 0.0001)
  path.commands.clear
  path.commands.size.should eq(2)
end
