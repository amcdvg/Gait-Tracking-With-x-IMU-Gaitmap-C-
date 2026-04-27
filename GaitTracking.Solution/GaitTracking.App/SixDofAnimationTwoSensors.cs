// =============================================================================
// SixDofAnimationTwoSensors.cs (GaitTracking.App)
// Thin forwarder — delegates to GaitTracking.UI.Animation.SixDofAnimationTwoSensors
// which is the canonical implementation matching Python SixDofAnimationTwoSensors.py
// =============================================================================
using GaitTracking.UI.Animation;

namespace GaitTracking.App
{
    /// <summary>
    /// Forwards all calls to the canonical UI implementation.
    /// Kept here so callers inside GaitTracking.App namespace resolve correctly.
    /// </summary>
    public static class SixDofAnimationTwoSensors
    {
        public static void Run(
            double[,] p1, double[,,] R1,
            double[,] p2, double[,,] R2,
            double fs,
            int      samplePlotFreq = 2,
            double[]? spinArray     = null,
            string   trail          = "All",
            double   axisLength     = 0.009,
            string   xlabel         = "X (m)",
            string   ylabel         = "Y (m)",
            string   zlabel         = "Z (m)",
            string   title          = "6DOF Animation",
            bool     showLegend     = true,
            bool     freezeR2       = true)
        {
            GaitTracking.UI.Animation.SixDofAnimationTwoSensors.Run(
                p1, R1, p2, R2, fs,
                samplePlotFreq: samplePlotFreq,
                spinArray:      spinArray,
                trail:          trail,
                axisLength:     axisLength,
                xlabel:         xlabel,
                ylabel:         ylabel,
                zlabel:         zlabel,
                title:          title,
                showLegend:     showLegend,
                freezeR2:       freezeR2);
        }
    }
}
