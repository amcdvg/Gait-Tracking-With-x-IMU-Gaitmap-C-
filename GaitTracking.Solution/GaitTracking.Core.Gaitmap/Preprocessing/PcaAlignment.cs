// =============================================================================
// PcaAlignment.cs — Exact port of gaitmap/preprocessing/sensor_alignment/_pca_alignment.py
// Implements align_pca_2d_single_sensor and PcaAlignment class.
// Uses MathNet.Numerics SVD instead of sklearn.PCA.
// =============================================================================
using System;
using System.Linq;
using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.LinearAlgebra.Double;

namespace GaitTracking.Core.Gaitmap.Preprocessing
{
    /// <summary>
    /// Result of PCA alignment — matches Python dict returned by align_pca_2d_single_sensor.
    /// </summary>
    public class PcaAlignmentResult
    {
        /// <summary>Rotated sensor data [N, 6] columns: acc_x,acc_y,acc_z,gyr_x,gyr_y,gyr_z.</summary>
        public double[,] AlignedData { get; init; } = new double[0, 6];
        /// <summary>3x3 rotation matrix applied to the data.</summary>
        public double[,] Rotation    { get; init; } = new double[3, 3];
        /// <summary>PCA main component [2] in gyr_x / gyr_y 2D plane.</summary>
        public double[] PcaComponents { get; init; } = Array.Empty<double>();
        /// <summary>Normalised PCA components [2,2].</summary>
        public double[,] NormalizedPcaComponents { get; init; } = new double[2, 2];
    }

    /// <summary>
    /// Port of PcaAlignment — aligns target_axis to main foot rotation plane via PCA.
    /// Usage: new PcaAlignment("y", ("gyr_x","gyr_y")).Align(data)
    /// data: [N,6] columns 0-2=acc_xyz, 3-5=gyr_xyz.
    /// </summary>
    public class PcaAlignment
    {
        public string TargetAxis { get; }
        public (string a, string b) PcaPlaneAxis { get; }

        // ---- Result attributes (suffix _ = fitted) ----
        public double[,] AlignedData_ { get; private set; } = new double[0, 6];
        public double[,] Rotation_    { get; private set; } = new double[3, 3];
        public double[,] NormalizedPcaComponents_ { get; private set; } = new double[2, 2];

        public double[,]? Data { get; private set; }

        public PcaAlignment(string targetAxis = "y", (string, string)? pcaPlaneAxis = null)
        {
            TargetAxis   = targetAxis;
            PcaPlaneAxis = pcaPlaneAxis ?? ("gyr_x", "gyr_y");
        }

        // -------------------------------------------------------------------------
        // Align — mirrors Python PcaAlignment.align(data, **_)
        // data [N,6]: acc_x, acc_y, acc_z, gyr_x, gyr_y, gyr_z
        // -------------------------------------------------------------------------
        public PcaAlignment Align(double[,] data)
        {
            Data = data;
            var result = AlignPca2dSingleSensor(data, TargetAxis, PcaPlaneAxis);
            AlignedData_           = result.AlignedData;
            Rotation_              = result.Rotation;
            NormalizedPcaComponents_ = result.NormalizedPcaComponents;
            return this;
        }

        // -------------------------------------------------------------------------
        // align_pca_2d_single_sensor — exact port
        // pca plane columns: ("gyr_x","gyr_y") → column indices 3 and 4
        // -------------------------------------------------------------------------
        public static PcaAlignmentResult AlignPca2dSingleSensor(
            double[,] dataset, string targetAxis, (string a, string b) pcaPlaneAxis)
        {
            int N = dataset.GetLength(0);

            // Resolve column indices
            int colA = ColumnIndex(pcaPlaneAxis.a);
            int colB = ColumnIndex(pcaPlaneAxis.b);

            // Extract 2D plane: [N, 2]
            double[,] plane = new double[N, 2];
            for (int i = 0; i < N; i++) { plane[i, 0] = dataset[i, colA]; plane[i, 1] = dataset[i, colB]; }

            // PCA of [N,2] via SVD (mirrors sklearn.PCA(n_components=2).fit)
            var (components, _) = Pca2D(plane);  // components: [2,2], row = component

            // --- Normalise sign conventions (exact Python logic) ---
            // angle = find_signed_3d_angle(components[1], components[0], [0,0,1])
            double[] c0 = new[] { components[0, 0], components[0, 1], 0.0 };
            double[] c1 = new[] { components[1, 0], components[1, 1], 0.0 };
            double angle = FindSigned3dAngle(c1, c0, new[] { 0.0, 0.0, 1.0 });
            double angleDeg = angle * 180.0 / Math.PI;

            if (angleDeg < 0) { components[1, 0] *= -1; components[1, 1] *= -1; }
            if (components[0, 0] < 0) { components[0, 0] *= -1; components[0, 1] *= -1; components[1, 0] *= -1; components[1, 1] *= -1; }

            // pca_main_component_axis = [comp[0,0], comp[0,1], 0]
            double[] pcaMainAxis = new[] { components[0, 0], components[0, 1], 0.0 };

            // Build right-handed coordinate system
            double[] xAxis, yAxis, zAxis = new[] { 0.0, 0.0, 1.0 };
            if (targetAxis.ToLower() == "y")
            {
                yAxis = pcaMainAxis;
                xAxis = Cross(yAxis, zAxis); Normalise(ref xAxis);
            }
            else // x
            {
                xAxis = pcaMainAxis;
                yAxis = Cross(zAxis, xAxis); Normalise(ref yAxis);
            }

            // rotation_matrix = [x; y; z]  (rows)
            double[,] rotMat = new double[3, 3];
            for (int c = 0; c < 3; c++) { rotMat[0, c] = xAxis[c]; rotMat[1, c] = yAxis[c]; rotMat[2, c] = zAxis[c]; }

            // Apply rotation: rotated = (R * data^T)^T = data * R^T
            double[,] aligned = RotateDataset(dataset, rotMat);

            return new PcaAlignmentResult
            {
                AlignedData           = aligned,
                Rotation              = rotMat,
                PcaComponents         = new[] { components[0, 0], components[0, 1] },
                NormalizedPcaComponents = components
            };
        }

        // -------------------------------------------------------------------------
        // PCA of Nx2 matrix via SVD (sklearn.PCA equivalent)
        // Returns (components [2,2], explainedVarianceRatio [2])
        // -------------------------------------------------------------------------
        private static (double[,] components, double[] explainedVarianceRatio) Pca2D(double[,] X)
        {
            int N = X.GetLength(0);
            // Centre
            double m0 = 0, m1 = 0;
            for (int i = 0; i < N; i++) { m0 += X[i, 0]; m1 += X[i, 1]; }
            m0 /= N; m1 /= N;
            double[,] Xc = new double[N, 2];
            for (int i = 0; i < N; i++) { Xc[i, 0] = X[i, 0] - m0; Xc[i, 1] = X[i, 1] - m1; }

            // SVD of Xc (MathNet)
            var mat = DenseMatrix.OfArray(Xc);
            var svd = mat.Svd(computeVectors: true);

            // sklearn convention: components = rows of V^T  (right singular vectors)
            // MathNet SVD: Xc = U * S * VT → VT rows = right singular vectors
            var VT = svd.VT;
            double[,] components = new double[2, 2];
            for (int r = 0; r < 2; r++)
                for (int c = 0; c < 2; c++)
                    components[r, c] = VT[r, c];

            // Explained variance ratio (sigma^2 / sum(sigma^2))
            var singVals = svd.S;
            double totalVar = 0; for (int i = 0; i < singVals.Count; i++) totalVar += singVals[i] * singVals[i];
            double[] evr = new double[2];
            for (int i = 0; i < 2; i++) evr[i] = (singVals[i] * singVals[i]) / totalVar;

            return (components, evr);
        }

        // -------------------------------------------------------------------------
        // rotate_dataset — mirrors gaitmap.utils.rotations.rotate_dataset
        // Applies rotation matrix R to each sample: col_vec = R * sample
        // data [N,6], R [3,3] → result [N,6] (acc+gyr each rotated by R)
        // -------------------------------------------------------------------------
        private static double[,] RotateDataset(double[,] data, double[,] R)
        {
            int N = data.GetLength(0);
            double[,] result = new double[N, 6];
            for (int i = 0; i < N; i++)
            {
                // Rotate acc (cols 0-2)
                for (int r = 0; r < 3; r++)
                    for (int c = 0; c < 3; c++)
                        result[i, r] += R[r, c] * data[i, c];
                // Rotate gyr (cols 3-5)
                for (int r = 0; r < 3; r++)
                    for (int c = 0; c < 3; c++)
                        result[i, 3 + r] += R[r, c] * data[i, 3 + c];
            }
            return result;
        }

        // -------------------------------------------------------------------------
        // find_signed_3d_angle — mirrors gaitmap.utils.rotations.find_signed_3d_angle
        // Signed angle from v1 to v2 around ref_axis.
        // -------------------------------------------------------------------------
        private static double FindSigned3dAngle(double[] v1, double[] v2, double[] refAxis)
        {
            double dot = v1[0]*v2[0] + v1[1]*v2[1] + v1[2]*v2[2];
            double[] cr = Cross(v1, v2);
            double cross_dot = cr[0]*refAxis[0] + cr[1]*refAxis[1] + cr[2]*refAxis[2];
            double unsignedAngle = Math.Atan2(
                Math.Sqrt(cr[0]*cr[0]+cr[1]*cr[1]+cr[2]*cr[2]), dot);
            return cross_dot >= 0 ? unsignedAngle : -unsignedAngle;
        }

        private static double[] Cross(double[] a, double[] b)
            => new[] { a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0] };

        private static void Normalise(ref double[] v)
        {
            double n = Math.Sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
            if (n > 1e-12) { v[0]/=n; v[1]/=n; v[2]/=n; }
        }

        // Map column name → index in [acc_x, acc_y, acc_z, gyr_x, gyr_y, gyr_z]
        private static int ColumnIndex(string col) => col switch
        {
            "acc_x" => 0, "acc_y" => 1, "acc_z" => 2,
            "gyr_x" => 3, "gyr_y" => 4, "gyr_z" => 5,
            _ => throw new ArgumentException($"Unknown column: {col}")
        };
    }
}
