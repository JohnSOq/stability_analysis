namespace StabilityAnalysis;

public class ProcessParameters
    {
        /// <summary>
        /// Depth of the melt pool when scanning on powder. This sets the cross section of the structure that
        /// is being built, so it is the one that belongs in any second moment of area or torsion constant.
        /// </summary>
        public double PowderMeltPoolDepthMm;

        /// <summary>
        /// Depth of the melt pool when scanning on already solid material. This is the thickness of the sheet
        /// that melts and re-solidifies in one pass, so it is the one that drives the shrinkage load. It is
        /// deliberately not the powder layer thickness: re-scanning a layer with no new powder still curls the
        /// part, which a load tied to the layer thickness cannot express.
        /// </summary>
        public double ShrinkageSheetDepthMm;

        public double Shrinkage;

    }





