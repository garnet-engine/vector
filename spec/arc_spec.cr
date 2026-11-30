require "spec"
require "../src/garnet-vector"

alias ArcVector = Garnet::Vector

it "retains elliptical arcs and flattens them to the requested error bound" do
  path = ArcVector::Path.build { |p| p.ellipse(0, 0, 100, 20, 0, 0, 2*::Math::PI); p.close }
  fine = path.contours(0.01).first
  fine.size.should be > path.contours(1.0).first.size
  fine.first[0].should be_close(100, 1e-9)
  fine.each_cons(2) do |pair|
    a, b = pair[0], pair[1]
    # Each chord midpoint stays near the corresponding analytic ellipse point.
    ta, tb = ::Math.atan2(a[1]/20, a[0]/100), ::Math.atan2(b[1]/20, b[0]/100)
    tb += 2*::Math::PI if tb < ta
    mid = (ta + tb)/2
    error = ::Math.sqrt((100*::Math.cos(mid) - (a[0] + b[0])/2)**2 + (20*::Math.sin(mid) - (a[1] + b[1])/2)**2)
    error.should be <= 0.01001
  end
end

it "connects center arcs, handles direction and keeps the current point after close" do
  path = ArcVector::Path.build { |p| p.move_to(0, 0); p.arc(10, 10, 5, 0, ::Math::PI); p.close; p.line_to(1, 0) }
  points = path.contours.first
  points[1].should eq({15.0, 10.0})
  points.any? { |p| p[1] > 14.9 }.should be_true
  reverse = ArcVector::Path.build { |p| p.arc(10, 10, 5, 0, ::Math::PI, counterclockwise: true) }
  reverse.contours.first.any? { |p| p[1] < 5.1 }.should be_true
  path.contours.last.last.should eq({1.0, 0.0})
end

it "normalizes SVG arcs, scales small radii and preserves exact endpoints" do
  path = ArcVector::Path.build { |p| p.move_to(0, 0); p.svg_arc_to(2, 2, 0, false, true, 10, 0) }
  path.contours.first.last.should eq({10.0, 0.0})
  path.contours(0.01).first.any? { |p| p[1] < -4.9 }.should be_true
  line = ArcVector::Path.build { |p| p.move_to(0, 0); p.svg_arc_to(0, 2, 45, false, true, 10, 0); p.svg_arc_to(2, 2, 0, true, false, 10, 0) }
  line.contours.first.should eq([{0.0, 0.0}, {10.0, 0.0}])
  expect_raises(ArgumentError) { ArcVector::Path.build { |p| p.arc(0, 0, -1, 0, 1) } }
  expect_raises(ArgumentError) { ArcVector::Path.build { |p| p.ellipse(0, 0, 1, 1, Float64::NAN, 0, 1) } }
end

it "selects all SVG large-arc/sweep combinations and rotated ellipses" do
  [false, true].each do |large|
    [false, true].each do |sweep|
      path = ArcVector::Path.build { |p| p.move_to(10, 0); p.svg_arc_to(-10, -10, 0, large, sweep, 0, 10) }
      points = path.contours(0.001).first
      center = large == sweep ? 10.0 : 0.0
      points.each { |p| ::Math.sqrt((p[0] - center)**2 + (p[1] - center)**2).should be_close(10, 1e-8) }
      length = points.each_cons(2).sum { |pair| ::Math.sqrt((pair[1][0] - pair[0][0])**2 + (pair[1][1] - pair[0][1])**2) }
      length.should be_close((large ? 15 : 5)*::Math::PI, 0.01)
    end
  end
  phi = ::Math::PI/6
  path = ArcVector::Path.build do |p|
    p.move_to(10*::Math.cos(phi), 10*::Math.sin(phi))
    p.svg_arc_to(10, 5, 30, false, true, -5*::Math.sin(phi), 5*::Math.cos(phi))
  end
  path.contours(0.001).first.each do |point|
    x = point[0]*::Math.cos(phi) + point[1]*::Math.sin(phi)
    y = -point[0]*::Math.sin(phi) + point[1]*::Math.cos(phi)
    (x*x/100 + y*y/25).should be_close(1, 1e-8)
  end
end

it "limits whole turns, rejects excessive subdivision and preserves builder snapshots" do
  builder = ArcVector::Path::Builder.new
  builder.arc(0, 0, 10, 0, 20*::Math::PI)
  first = builder.finish
  points = first.contours(0.01).first
  points.last.should eq(points.first)
  builder.line_to(100, 100)
  first.contours(0.01).first.last.should eq(points.first)
  expect_raises(ArgumentError, "subdivision limit") { first.contours(1e-30) }
  ArcVector::Path.build { |p| p.arc(0, 0, 0, 0, 1) }.contours.first.uniq.should eq([{0.0, 0.0}])
  ArcVector::Path.build { |p| p.arc(0, 0, 10, 1, 1) }.contours.should be_empty
end

it "builds circle and rounded-rectangle helpers from analytic arcs" do
  ArcVector::Path.circle(0, 0, 10).contours(0.0001).first.each do |p|
    ::Math.sqrt(p[0]*p[0] + p[1]*p[1]).should be_close(10, 1e-9)
  end
  ArcVector::Path.round_rect(0, 0, 20, 20, 5).contours(0.0001).first.each do |p|
    if p[0] > 15 && p[1] < 5
      ::Math.sqrt((p[0] - 15)**2 + (p[1] - 5)**2).should be_close(5, 1e-9)
    end
  end
end
