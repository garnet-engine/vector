require "spec"
require "../src/garnet-vector"

it "reverses cubic and arc geometry while preserving contour closure" do
  path = Garnet::Vector::Path.build { |p| p.move_to(1, 2); p.curve_to(3, 4, 5, 6, 7, 8) }
  reversed = path.reverse
  reversed.commands.first.a.should eq({7.0, 8.0})
  reversed.commands.last.should eq(Garnet::Vector::Command.new(Garnet::Vector::Verb::Cubic, {5.0, 6.0}, {3.0, 4.0}, {1.0, 2.0}))
  reversed.reverse.commands.should eq(path.commands)
  circle = Garnet::Vector::Path.circle(10, 10, 5)
  circle.reverse.measure.contours.first.closed?.should be_true
  circle.reverse.commands.find(&.verb.arc?).not_nil!.c[1].should be < 0
end

it "morphs compatible paths without mutating either resource" do
  a = Garnet::Vector::Path.rect(0, 0, 10, 10)
  b = Garnet::Vector::Path.rect(10, 20, 30, 40)
  a.morph(b, 0.5).bounds.should eq({5.0, 10.0, 25.0, 35.0})
  a.bounds.should eq({0.0, 0.0, 10.0, 10.0})
  Garnet::Vector::Path.circle(0, 0, 5).morph(Garnet::Vector::Path.circle(10, 10, 15), 0.5).bounds.not_nil![0].should be_close(-5, 0.00001)
  expect_raises(ArgumentError) { a.morph(Garnet::Vector::Path.circle(0, 0, 5), 0.5) }
  expect_raises(ArgumentError) { a.morph(b, Float64::NAN) }
  expect_raises(ArgumentError) { a.morph(b, 1.1) }
end

it "reverses repeated closures and segments following a closed contour" do
  path = Garnet::Vector::Path.build do |p|
    p.rect(0, 0, 10, 10)
    p.close
    p.line_to(20, 0)
  end
  path.reverse.measure.length.should be_close(60, 0.00001)
  path.reverse.measure.contours.map(&.closed?).should eq([true, false])
end

it "builds analytic arcs tangent to two lines with predictable degeneracies" do
  path = Garnet::Vector::Path.build do |p|
    p.move_to(0, 0)
    p.arc_to(10, 0, 10, 10, 2)
  end
  commands = path.commands
  commands[1].a[0].should be_close(8, 0.00001)
  arc = commands.last
  arc.verb.arc?.should be_true
  arc.a[0].should be_close(8, 0.00001)
  arc.a[1].should be_close(2, 0.00001)
  arc.endpoint.not_nil![1].should be_close(2, 0.00001)
  path.measure.length.should be_close(8 + Math::PI, 0.00001)
  empty = Garnet::Vector::Path.build { |p| p.arc_to(1, 2, 3, 4, 5) }
  empty.commands.first.a.should eq({1.0, 2.0})
  line = Garnet::Vector::Path.build { |p| p.move_to(0, 0); p.arc_to(10, 0, 20, 0, 5) }
  line.commands.last.verb.line?.should be_true
  expect_raises(ArgumentError) { Garnet::Vector::Path.build { |p| p.arc_to(0, 0, 1, 1, -1) } }
end
