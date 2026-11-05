using Clipper2ZLib;
using NUnit.Framework;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// A layer's regions: each positive path with the holes it holds. Square rings: 0..30 with a hole 2..28, and inside
    /// that hole 3..27 with a hole 5..25.
    /// </summary>
    [TestFixture]
    public class LayerRegionTests
    {
        private static Path64 Square(long a, long b, bool hole)
        {
            var p = new Path64 { new Point64(a, a), new Point64(b, a), new Point64(b, b), new Point64(a, b) };
            if (hole)
                p.Reverse();
            return p;
        }

        private static readonly Path64 Outer = Square(0, 30, false), OuterHole = Square(2, 28, true),
            Inner = Square(3, 27, false), InnerHole = Square(5, 25, true);

        private static void AssertRings(List<LayerRegion> regions, Paths64 layer)
        {
            Assert.That(regions.Count, Is.EqualTo(2));
            var outer = regions.Single(r => r.ContourAndHoles[0] == Outer);
            var inner = regions.Single(r => r.ContourAndHoles[0] == Inner);
            Assert.That(outer.ContourAndHoles, Is.EqualTo(new Paths64 { Outer, OuterHole }), "the outer ring holds its own hole only");
            Assert.That(inner.ContourAndHoles, Is.EqualTo(new Paths64 { Inner, InnerHole }), "the inner ring holds its hole");
            Assert.That(outer.Index, Is.EqualTo(layer.IndexOf(Outer)));
            Assert.That(inner.Index, Is.EqualTo(layer.IndexOf(Inner)));
        }

        [Test]
        public void ARingInsideAnothersHoleKeepsItsOwnHole()
        {
            var layer = new Paths64 { Outer, OuterHole, Inner, InnerHole };
            AssertRings(LayerRegion.CreateConnectionRegions(layer), layer);
        }

        [Test]
        public void AHoleBeforeItsContourStillBelongsToIt()
        {
            var layer = new Paths64 { InnerHole, OuterHole, Inner, Outer };
            AssertRings(LayerRegion.CreateConnectionRegions(layer), layer);
        }
    }
}
