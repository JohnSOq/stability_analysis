namespace StabilityAnalysis;

public class RayCantileverAnalyser
{




    public double ComputeDeflection(List<RayRep> rays, StabilityAnalysisSettings settings)
    {
        //Step 1: check the maximum stable rank across all cantilevers and discarg cantilevers that do not include said rank
        
        //Step2: identify main cantilever directn
        FilterCantileversAndGetMainDirection(rays, settings, out var filteredRays, out var systemRotation);

        double[] globalStiffnessMatrix = new double[3];//K11, K12, K22
        double[] globalLoad = new double[2];

        if (filteredRays.Any(r => r.ClosestMaxRankIntersection < 0.01))
        {
            return 0; //if the point of analysis is so close to the anchor point, we assume no deflection is possible and return 0. think this through...
        }
        
        foreach (var cantileverRep in filteredRays)
        {
            AddStiffnessAndLoad(cantileverRep, ref globalStiffnessMatrix, systemRotation, ref globalLoad, settings);
        }


        double det = globalStiffnessMatrix[0] * globalStiffnessMatrix[2] - globalStiffnessMatrix[1] * globalStiffnessMatrix[1];
        double deflection = (globalLoad[0] * globalStiffnessMatrix[2] - globalLoad[1] * globalStiffnessMatrix[1]) / det;
        if(double.IsNaN(deflection))
        {
            deflection = 0;
        }

        return deflection;
    }

    //Check the intersected maximum rank in all directions, filter out all rays which never intersect with that rank
    // from the admitted rays, identify the orientation with the smallest distance to that rank.
    private void FilterCantileversAndGetMainDirection(List<RayRep> rays, StabilityAnalysisSettings setting, out List<RayRep> filteredRays, out double mainOrientation)
    {
        var prefilteredRays = rays.Where(r => r.DirectionConnectionToMid || !setting.OnlyUseMidConnectedRays).ToList(); //if only rays with direct connection to mid are allowed, filter out the rest
        int maxRank = prefilteredRays.Max(r => r.MaxRank);
        
        double shortestDistance = double.MaxValue;
        mainOrientation = -1;
        filteredRays = new List<RayRep>();
        foreach (var ray in prefilteredRays)
        {
            if (ray.MaxRank == maxRank)
            {
                filteredRays.Add(ray);
                if (ray.DirectionConnectionToMid && ray.ClosestMaxRankIntersection < shortestDistance)
                    shortestDistance = ray.ClosestMaxRankIntersection;
                mainOrientation = ray.Orientation;
            }
        }
    }

    public void AddStiffnessAndLoad(RayRep cantilever, ref double[] matrix,double systemRotation, ref double[] load, StabilityAnalysisSettings settings)
    {
        var process = settings.ProcessParameters;

        //Thickness at anchor point is used to model the difference between direct connection to mid and then case where there is no direct connection in´side the part.
        double thicknessAnchorPoint = 0;
        if (cantilever.DirectionConnectionToMid)
        {
            thicknessAnchorPoint = settings.ProcessParameters.MeltPoolDepth + cantilever.MaxRank * settings.ProcessParameters.LayerThickness;
        }
        else
        {
            thicknessAnchorPoint = settings.ProcessParameters.MeltPoolDepth ;
        }
        
        
        double thicknessAtTip = settings.ProcessParameters.MeltPoolDepth;


        //Stiffness
       
        //K_i_global = R_i · K_local_i · R_i^T
        //K_i_global = EIL · [ 12        -6L_i · c_i       ]
        //                   [ -6L_i·c_i  4L_i²  · c_i²    ]



        //DOEs 1: Z-displacement, 2: Rotation at tip
        double hA = thicknessAnchorPoint;
        double hT = thicknessAtTip;
        double I_A = hA * hA * hA / 12;
        double l = cantilever.ClosestMaxRankIntersection;
        double I_eff = I_A;

        double mA = process.LayerThickness * process.totalShrinkage * 0.5 * hA;
        double moment = mA;

        if (hA > hT) //compute effective values for stiffness and moment
        {
            double beta = hT / hA;
            double oneMinusb = 1.0 - beta;
            double lnb = Math.Log(beta);
            double J = 2 * beta - beta * beta / 2 - lnb - 1.5;
            I_eff = I_A * oneMinusb * oneMinusb * oneMinusb / (12 * J);
            double P = beta - lnb - 1;
             moment = process.LayerThickness * process.totalShrinkage * 0.5 * hA * oneMinusb * P / J;
        }

        double c = Math.Cos(cantilever.Orientation-systemRotation);
        double IL = I_eff / (l * l * l);
        matrix[0] += IL *  12;
        matrix[1]+= -IL *  6 * l * c;
        matrix[2] += IL *  4 * l * l * c * c;
        
        load[1] += c * moment;

        
        //additional moment and force term from deformatin of mid region
        //Δf_i = EI_i/L_i² · [ 18·θ_0·c_i  ]
        //                    [ 10·θ_0·c_i·L ]

        double lengthMid = cantilever.FarthestDistanceInComponent- cantilever.ClosestMaxRankIntersection;
        double rotationAtAnchor = GetAnchorRotation(process, lengthMid, thicknessAnchorPoint);
        load[0] += settings.MidDeformationScale* IL * 18 * rotationAtAnchor * c * l;
        load[1] += settings.MidDeformationScale * IL *10* rotationAtAnchor * c  * l*l;
        


        
    }

    private double GetAnchorRotation(ProcessParameters process, double midlengths, double midHeight)
    { //θ_0 = u4 / H = j·α·ΔT · W / (2H)

        return process.LayerThickness*process.totalShrinkage * 0.5 *midlengths/midHeight;

    }

    public void AddMoment(CantileverRep cantilever, ref double[] load, double young, double shrinkage,
        double layerthickness)
    {
        double averageThickness = (cantilever.thicknessAnchor + cantilever.thicknessTip) / 2.0;
        double moment = young*layerthickness* shrinkage *averageThickness * 0.5;
        double c = Math.Cos(cantilever.angleFromMain);
        load[1]+=c* moment;
    }



}