namespace StabilityAnalysis;

public class RayCantileverAnalyser
{




    public double ComputeDeflection(List<CantileverRep> cantilevers, StabilityAnalysisSettings settings)
    {
        //Step 1: check the maximum stable rank across all cantilevers and discarg cantilevers that do not include said rank
        int maxRank = cantilevers.Max(c => c.StableRank);

        var selectedCantilevers = cantilevers.Where(c => c.StableRank == maxRank).ToList();

        //Step2: identify main cantilever directn
        double systemRotation = GetMainCantileverDirection(selectedCantilevers);

        double[] globalStiffnessMatrix = new double[3];//K11, K12, K22
        double[] globalLoad = new double[2];

        foreach (var cantileverRep in selectedCantilevers)
        {
            AddStiffnessAndLoad(cantileverRep, ref globalStiffnessMatrix, systemRotation, ref globalLoad, settings);
        }


        double det = globalStiffnessMatrix[0] * globalStiffnessMatrix[2] - globalStiffnessMatrix[1] * globalStiffnessMatrix[1];
        double deflection = (globalLoad[0] * globalStiffnessMatrix[2] - globalLoad[1] * globalStiffnessMatrix[1]) / det;

        return deflection;
    }

    private double GetMainCantileverDirection(List<CantileverRep> cantilevers)
    {
        double inwardAnchorDistance =
            cantilevers[0].angleFromMain == 0 ? cantilevers[0].DownfacingLengths : double.MaxValue;
        double shortestDistance = double.MaxValue;
        int mainCantileverIndex = -1;
        for (int i = 0; i < cantilevers.Count; i++)
        {
            if (cantilevers[i].DownfacingLengths < shortestDistance)
            {
                shortestDistance = cantilevers[i].DownfacingLengths;
                mainCantileverIndex = i;
            }
        }

        if (shortestDistance < 0.9 * inwardAnchorDistance)
        {
            return cantilevers[mainCantileverIndex].angleFromMain;
        }
        else
        {
            return 0;
        }
    }

    public void AddStiffnessAndLoad(CantileverRep cantilever, ref double[] matrix,double systemRotation, ref double[] load, StabilityAnalysisSettings settings)
    {
        var process = settings.ProcessParameters;
        //Stiffness
        //I_i = w · h_i³ / 12
        //K_i   = EI_i/L_i³ · [ 12        -6L_i·c_i   ]
        //                    [ -6L_i·c_i  4L_i²·c_i² ]
        //DOEs 1: Z-displacement, 2: Rotation at tip
        double hA = cantilever.thicknessAnchor;
        double hT = cantilever.thicknessTip;
        double beta = hT / hA;

        double I_A = hA * hA * hA / 12;
        double I_T = hT * hT * hT / 12;
        double oneMinusb  = 1.0 - beta;

        double l = cantilever.DownfacingLengths;
        double lnb = Math.Log(beta);
        double J = 2*beta - beta * beta / 2 - lnb - 1.5;

        double I_eff = I_A*oneMinusb*oneMinusb* oneMinusb / (12*J);

        double IL = I_eff / (l * l * l);



        //K_i_global = R_i · K_local_i · R_i^T
        //K_i_global = EIL · [ 12        -6L_i · c_i       ]
        //                   [ -6L_i·c_i  4L_i²  · c_i²    ]


        double c = Math.Cos(cantilever.angleFromMain-systemRotation);


        matrix[0] += IL *  12;
        matrix[1]+= -IL *  6 * l * c;
        matrix[2] += IL *  4 * l * l * c * c;



        //moment from shrinkage in down facing cantilever
        //M_eff = E · j · α·ΔT · (h1/2) · (1-β)·P(β)/J(β)
        double P = beta - lnb - 1;
        double mA = process.LayerThickness * process.totalShrinkage * 0.5 * hA;
        double mT = process.LayerThickness * process.totalShrinkage * 0.5 * hT;
        double moment =  process.LayerThickness  * process.totalShrinkage * 0.5 * hA * oneMinusb * P / J;
        load[1] += c * moment;

        
        //additional moment and force term from deformatin of mid region
        //Δf_i = EI_i/L_i² · [ 18·θ_0·c_i  ]
        //                    [ 10·θ_0·c_i·L ]

        double rotationAtAnchor = GetAnchorRotation(process, cantilever.MidLengths, cantilever.thicknessMid);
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