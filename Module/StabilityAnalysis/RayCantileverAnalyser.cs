using System.Diagnostics;
using System.Linq;

namespace StabilityAnalysis;

public class RayCantileverAnalyser
{
    #region cantilever spider with factorization
    public double ComputeDeflection(FactorizedRankedRayCastResult rays, StabilityAnalysisSettings settings, double contourOffset)
    {
        double[] globalStiffnessMatrix = new double[6];//K11, K12, K13,K22, K23, K33
        double[] globalRHS = new double[3];

        foreach (var cantileverRep in rays.Rays)
        {
            AddStiffnessAndRHS(cantileverRep, settings, rays.StableDepth, ref globalStiffnessMatrix, ref globalRHS,contourOffset);
        }
        return Solve3x3Symmetric(globalStiffnessMatrix, globalRHS);

    }

    public static double Solve3x3Symmetric(double[] K, double[] F)
    {
        double k00 = K[0], k01 = K[1], k02 = K[2];
        double k11 = K[3], k12 = K[4];
        double k22 = K[5];

        double f0 = F[0], f1 = F[1], f2 = F[2];

        // Cofactors of the symmetric matrix (used both for det and adjugate)
        double c00 = k11 * k22 - k12 * k12;
        double c01 = k12 * k02 - k01 * k22;   // = -(k01*k22 - k12*k02)
        double c02 = k01 * k12 - k11 * k02;

        double det = k00 * c00 + k01 * c01 + k02 * c02;

        // A non-finite determinant means the assembled system was already poisoned - typically an infinite
        // stiffness from a zero-length cantilever. Note Math.Abs(det) < eps does NOT catch this: every
        // comparison against NaN is false, so a NaN determinant would slip through and silently yield a NaN
        // deflection. Report it rather than absorb it: the caller treats NaN as "not evaluated", and the
        // warning makes the underlying geometry problem findable instead of quietly degrading results.
        if (!double.IsFinite(det))
        {
            ReportNonFiniteSystem(K, F, det);
            return double.NaN;
        }

        const double eps = 1e-14;
        if (Math.Abs(det) < eps)
        {
            return 0;
        }

        double invDet = 1.0 / det;

        // x = K^{-1} * F, using symmetric adjugate (cofactor) matrix
        double deflection = (c00 * f0 + c01 * f1 + c02 * f2) * invDet;

        return deflection;
    }


    // Warnings are capped so a systematic problem cannot bury the console; the count keeps the scale visible.
    private static int _nonFiniteSystemCount;
    private const int MaxNonFiniteWarnings = 20;

    private static void ReportNonFiniteSystem(double[] K, double[] F, double det)
    {
        int n = System.Threading.Interlocked.Increment(ref _nonFiniteSystemCount);
        if (n > MaxNonFiniteWarnings)
            return;
        Console.WriteLine($"WARNING: non-finite stiffness system (#{n}), det={det}. " +
                          $"K=[{string.Join(", ", K.Select(x => x.ToString("G6")))}] " +
                          $"F=[{string.Join(", ", F.Select(x => x.ToString("G6")))}]. Deflection reported as NaN.");
        if (n == MaxNonFiniteWarnings)
            Console.WriteLine($"WARNING: further non-finite stiffness warnings suppressed; check the NaN count in the results.");
    }

    /// <summary>Number of points whose stiffness system came out non-finite. Should stay at zero.</summary>
    public static int NonFiniteSystemCount => _nonFiniteSystemCount;

    // A cantilever cannot be shorter than this. lDown is a free length that divides the bending stiffness,
    // so zero gives infinite stiffness and poisons the whole assembled system. Below this the point is
    // effectively sitting on its own anchor and the deflection is negligible anyway, so the floor changes
    // nothing physical - it only removes the singularity.
    private const double MinCantileverLengthMm = 0.001;

    private void AddStiffnessAndRHS(FactorizedMidRayRep ray, StabilityAnalysisSettings settings, double layerDepth,ref double[] globalStiffness,ref double[] globalLoad,double contourOffset)
    {
       
        //compute bending stiffness
        double h_eff = 0.5 * (settings.ProcessParameters.PowderMeltPoolDepth + 0.5* layerDepth);
        double lDown = Math.Max(Math.Max( ray.ClosestMaxDepthIntersection, contourOffset), MinCantileverLengthMm);
        var I_eff = h_eff * h_eff * h_eff / 12;
        var a = 12 * I_eff / (lDown * lDown * lDown);
        double b = 6 * I_eff / (lDown * lDown);
        double d = 4 * I_eff / lDown;

        //torsion stiffness
        double nu = 0.3;  // add this if not already present
        double J_eff = RectTorsionConstant(h_eff, settings.ProcessParameters.PowderMeltPoolDepth);
        double g = J_eff / (2.0 * (1.0 + nu) * lDown);



        //add local stiffness to global stiffness matrix
        double c = Math.Cos(ray.Orientation);
        double s = Math.Sin(ray.Orientation);
        globalStiffness[0] += a;
        globalStiffness[1] += -b*s;
        globalStiffness[2] += b * c;
        globalStiffness[3] += g * c * c + d * s * s;
        globalStiffness[4] += s * c * (g - d);
        globalStiffness[5] += g * s * s + d * c * c;

        // Shrinkage moment: the shrinkage force of the sheet that re-solidifies in this pass, acting at an
        // eccentricity of half the effective section. Its thickness is SolidMeltPoolDepths, not the powder
        // layer thickness - re-scanning a layer with no new powder adds zero layer thickness and still curls
        // the part.
        double m_eff = ray.FactorizationDownCenter* settings.ProcessParameters.SolidMeltPoolDepths * settings.ProcessParameters.totalShrinkage * 0.5 * h_eff;
        double localForce = 0;
        double localTipMoment = -m_eff;


        //compute rotation at cantilever base
        var midLength = ray.ClosestContourIntersection - ray.ClosestMaxDepthIntersection;
        var midThickness = settings.ProcessParameters.PowderMeltPoolDepth + layerDepth;
        double anchorRotation = -GetAnchorRotation(settings.ProcessParameters, midLength, midThickness)*ray.FactorizationAtMid*settings.MidDeformationScale; //negative rotation = tip goes up
        double localTipForce = -6* I_eff * anchorRotation / (lDown * lDown) ;
        double localTipMomentFromAnchor = -2 * I_eff * anchorRotation / lDown;
        localTipMoment += localTipMomentFromAnchor;

        //rotate local load to global system
        globalLoad[0] += localTipForce;
        globalLoad[1] += -s * localTipMoment;
        globalLoad[2] += c * localTipMoment;
    }

    static double RectTorsionConstant(double h, double t = 1.0)
    {
        double aSide = Math.Max(h, t), bSide = Math.Min(h, t);
        return aSide * bSide * bSide * bSide *
               (1.0 / 3.0 - 0.21 * (bSide / aSide) * (1.0 - Math.Pow(bSide, 4) / (12.0 * Math.Pow(aSide, 4))));
    }


    private double GetAnchorRotation(ProcessParameters process, double midlengths, double midHeight)
    { //θ_0 = u4 / H = j·α·ΔT · W / (2H)

        // Same re-solidifying sheet as the tip moment above, so the same thickness. Leaving the powder layer
        // thickness here would keep the whole result proportional to it.
        return process.SolidMeltPoolDepths * process.totalShrinkage * 0.5 * midlengths / midHeight;

    }




    #endregion


}