using System.Net.WebSockets;
using Clipper2Lib;

public class ClipperTests
{

    public void RunTest()
    {

        Point64 p1 = new Point64(0, 0);
        Point64 p2 = new Point64(100, 0);
        Point64 p3 = new Point64(100, 100);
        Point64 p4 = new Point64(0, 100);

        Path64 closedPath = new Path64 { p1, p2, p3, p4 };

        Path64 holedPath = new Path64 { p4, p3, p2, p1 };


        Point64 center = new Point64(50, 50);

        var result =Clipper.PointInPolygon(center, closedPath);
        var result2 = Clipper.PointInPolygon(center, holedPath);

        bool wait = true;

    }


}