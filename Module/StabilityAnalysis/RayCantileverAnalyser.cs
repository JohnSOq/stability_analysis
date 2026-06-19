namespace StabilityAnalysis;

public class RayCantileverAnalyser
{

    public double ComputeDeflection(List<CantileverRep> cantilevers, ProcessParameters process)
    {

        double[] globalStiffnessMatrix = new double[3];//K11, K12, K22
        double[] globalLoad = new double[2];

        foreach (var cantileverRep in cantilevers)
        {
            AddStiffnessMatrix(cantileverRep,ref globalStiffnessMatrix,ref globalLoad, process);
        }


        double det = globalStiffnessMatrix[0] * globalStiffnessMatrix[2] - globalStiffnessMatrix[1] * globalStiffnessMatrix[1];
        double deflection = (globalLoad[0] * globalStiffnessMatrix[2] - globalLoad[1] * globalStiffnessMatrix[1]) / det;

        return deflection;
    }

    public void AddStiffnessMatrix(CantileverRep cantilever, ref double[] matrix, ref double[] load, ProcessParameters process)
    {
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

        double l = cantilever.Length;
        double lnb = Math.Log(beta);
        double J = 2*beta - beta * beta / 2 - lnb - 1.5;

        double I_eff = I_A*oneMinusb*oneMinusb* oneMinusb / (12*J);

        double IL = I_eff / (12.0 * l * l * l);



        //K_i_global = R_i · K_local_i · R_i^T
        //K_i_global = EIL · [ 12        -6L_i · c_i       ]
        //                   [ -6L_i·c_i  4L_i²  · c_i²    ]


        double c = Math.Cos(cantilever.angleFromMain);


        matrix[0] += IL *  12;
        matrix[1]+= -IL *  6 * l * c;
        matrix[2] += IL *  4 * l * l * c * c;

        //M_eff = E · j · α·ΔT · (h1/2) · (1-β)·P(β)/J(β)
        double P = beta - lnb - 1;

        double moment =  process.LayerThickness  * process.totalShrinkage * 0.5 * hA * oneMinusb * P / J;
        load[1] += c * moment;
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