// =============================================================================
// RtsKalman.cs — Exact port of _kalman_numba_funcs.py + _rts_kalman.py
// ESKF forward pass + RTS backward pass + correction pass.
// =============================================================================
using System;
using MathNet.Numerics.LinearAlgebra;
using MathNet.Numerics.LinearAlgebra.Double;
using GaitTracking.Core.Gaitmap.ZuptDetection;

namespace GaitTracking.Core.Gaitmap.TrajectoryReconstruction
{
    public class RtsKalmanResult
    {
        public double[,] Position    { get; init; } = new double[0, 3];
        public double[,] Velocity    { get; init; } = new double[0, 3];
        public double[,] Orientation { get; init; } = new double[0, 4]; // xyzw
        public double[,,] Covariance { get; init; } = new double[0, 9, 9];
        public bool[] Zupts          { get; init; } = Array.Empty<bool>();
    }

    /// <summary>
    /// Exact port of gaitmap RtsKalman.
    /// Default parameters match Python exactly:
    ///   zupt_variance=1e-7, velocity_error_variance=1e6, orientation_error_variance=1e-1
    ///   level_walking=true, NormZuptDetector(gyr, 0.05s, overlap=0.5, maximum, 34.0)
    /// </summary>
    public class RtsKalman
    {
        // ---- Parameters ----
        public double[] InitialOrientation   { get; set; } = new[] { 0.0, 0.0, 0.0, 1.0 }; // xyzw
        public double ZuptVariance           { get; set; } = 10e-8;
        public double VelocityErrorVariance  { get; set; } = 10e5;
        public double OrientationErrorVariance { get; set; } = 10e-2;
        public bool   LevelWalking           { get; set; } = true;
        public double LevelWalkingVariance   { get; set; } = 10e-8;
        public NormZuptDetector ZuptDetector { get; set; } = new NormZuptDetector(
            "gyr", 0.05, 0.5, null, "maximum", 34.0);

        // ---- Results ----
        public RtsKalmanResult? Result { get; private set; }

        private static readonly double[] GRAV_VEC = { 0.0, 0.0, 9.81 };

        // -------------------------------------------------------------------------
        // Estimate — mirrors RtsKalman.estimate(data, sampling_rate_hz)
        // data [N,6]: acc_x, acc_y, acc_z, gyr_x, gyr_y, gyr_z  (gyr in deg/s)
        // -------------------------------------------------------------------------
        public RtsKalman Estimate(double[,] data, double samplingRateHz)
        {
            int N = data.GetLength(0);

            // Extract acc and gyro (convert gyr to rad/s)
            double[,] acc  = new double[N, 3];
            double[,] gyro = new double[N, 3];
            for (int i = 0; i < N; i++)
            {
                acc[i,0]=data[i,0]; acc[i,1]=data[i,1]; acc[i,2]=data[i,2];
                gyro[i,0]=data[i,3]*Math.PI/180;
                gyro[i,1]=data[i,4]*Math.PI/180;
                gyro[i,2]=data[i,5]*Math.PI/180;
            }

            // ZUPT detection
            var detector = ZuptDetector.Clone().Detect(data, samplingRateHz);
            bool[] zupts = detector.PerSampleZupts;

            // Diagnostic: print ZUPT regions (Python ref: 4 regions [0,116],[174,182],[747,752],[813,890])
            int zuptCount = zupts.Count(z => z);
            Console.Write($"[ZUPT] total={zuptCount} regions=");
            bool inReg=false; int rs=0;
            for(int zi=0;zi<zupts.Length;zi++){
                if(zupts[zi]&&!inReg){rs=zi;inReg=true;}
                else if(!zupts[zi]&&inReg){Console.Write($"[{rs},{zi}]");inReg=false;}
            }
            if(inReg)Console.Write($"[{rs},{zupts.Length}]");
            Console.WriteLine();

            // Build noise matrices [9x9] process, [4x4] meas
            double[,] processNoise = new double[9, 9];
            for (int i = 3; i < 6; i++) processNoise[i,i] = VelocityErrorVariance;
            for (int i = 6; i < 9; i++) processNoise[i,i] = OrientationErrorVariance;

            double[,] measNoise = new double[4, 4];
            for (int i = 0; i < 3; i++) measNoise[i,i] = ZuptVariance;
            if (LevelWalking) measNoise[3,3] = LevelWalkingVariance;

            // Run all three passes
            var (pos, vel, ori, covs) = RtsKalmanUpdateSeries(
                acc, gyro, (double[])InitialOrientation.Clone(),
                samplingRateHz, measNoise, processNoise, zupts);

            Result = new RtsKalmanResult
            {
                Position    = pos,
                Velocity    = vel,
                Orientation = ori,
                Covariance  = covs,
                Zupts       = zupts
            };
            return this;
        }

        // =========================================================================
        // Forward pass — mirrors default_rts_kalman_forward_pass
        // =========================================================================
        private (
            double[,,] priorCov, double[,,] postCov,
            double[,] priorErr, double[,] postErr,
            double[,,] stateTransitions,
            double[,] positions, double[,] velocities, double[,] orientations)
        ForwardPass(
            double[,] acc, double[,] gyro, double[] q0,
            double sampHz, double[,] measNoise, double[,] processNoise, bool[] zupts)
        {
            int N = acc.GetLength(0);

            double[,,] priorCov   = new double[N+1, 9, 9];
            double[,,] postCov    = new double[N+1, 9, 9];
            double[,]  priorErr   = new double[N+1, 9];
            double[,]  postErr    = new double[N+1, 9];
            double[,]  positions  = new double[N+1, 3];
            double[,]  velocities = new double[N+1, 3];
            double[,]  orientations = new double[N+1, 4];
            double[,,] stateTransitions = new double[N, 9, 9];

            // Initial state
            for (int r=0;r<9;r++) for (int c=0;c<9;c++) { priorCov[0,r,c]=processNoise[r,c]; postCov[0,r,c]=processNoise[r,c]; }
            orientations[0,0]=q0[0]; orientations[0,1]=q0[1]; orientations[0,2]=q0[2]; orientations[0,3]=q0[3];

            // Transition matrix F (9x9), constant part
            // F[:3,3:6] = eye(3)/fs
            double[,] F = Eye9();
            for (int i=0;i<3;i++) F[i,3+i] = 1.0/sampHz;

            // Measurement matrices (4x9)
            double[,] H = new double[4, 9];
            // velocity: rows 0-2, cols 3-5
            H[0,3]=1; H[1,4]=1; H[2,5]=1;
            // level_walking: row 3 → z-position = col 2
            if (LevelWalking) H[3,2]=1;

            double[] measFunc = new double[4];
            measFunc[0]=measFunc[1]=measFunc[2]=1;
            if (LevelWalking) measFunc[3]=1;

            for (int i = 0; i < N; i++)
            {
                double[] a = Row(acc,i), g = Row(gyro,i);
                double[] q = Row(orientations,i);
                double[] p = Row(positions,i);
                double[] v = Row(velocities,i);

                // simple_navigation_equations
                double[] sigma = new[] { g[0]/sampHz, g[1]/sampHz, g[2]/sampHz };
                double[] dq   = QuatFromRotVec(sigma);
                double[] qNew = QuatMul(q, dq); QNorm(ref qNew);

                double[] rotAcc = RotateVector(qNew, a);
                double[] pNew = new double[3], vNew = new double[3];
                for (int c=0;c<3;c++)
                {
                    pNew[c] = p[c] + v[c]/sampHz + 0.5*(rotAcc[c]-GRAV_VEC[c])/(sampHz*sampHz);
                    vNew[c] = v[c] + (rotAcc[c]-GRAV_VEC[c])/sampHz;
                }

                SetRow(positions,  i+1, pNew);
                SetRow(velocities, i+1, vNew);
                SetRow(orientations,i+1, qNew);

                // State transition update: F[3:6,6:] = -skew(rotAcc)/fs
                double[,] Fi = (double[,])F.Clone();
                double[,] sk = Skew(rotAcc);
                for (int r=3;r<6;r++) for (int c=6;c<9;c++) Fi[r,c]=-sk[r-3,c-6]/sampHz;
                CopySlice(Fi, stateTransitions, i);

                // Predict error state
                double[] pe = MatVec9(Fi, RowN(postErr, i));
                SetRowN(priorErr, i+1, pe);

                // Predict covariance
                double[,] Pc = Slice9(postCov, i);
                double[,] FPFt = Add9(MatMat9(Fi,MatMat9(Pc,Transpose9(Fi))), processNoise);
                SetSlice9(priorCov, i+1, FPFt);

                if (zupts[i])
                {
                    double[,] Pp = Slice9(priorCov, i+1);
                    double[] pe1 = RowN(priorErr, i+1);

                    // innovation = measFunc * (measurement - H*priorErr)
                    double[] Hpe = MatVec4x9(H, pe1);
                    double[] meas = new double[4];
                    meas[0]=vNew[0]; meas[1]=vNew[1]; meas[2]=vNew[2];
                    if (LevelWalking) meas[3]=pNew[2];

                    double[] innov = new double[4];
                    for (int c=0;c<4;c++) innov[c] = measFunc[c]*(meas[c]-Hpe[c]);

                    // S = H P H^T + R
                    double[,] HP  = MatMat4x9x9(H, Pp);
                    double[,] HT  = Transpose4x9(H);
                    double[,] S   = Add4(MatMat4x9x4(HP, HT), measNoise);
                    double[,] Sinv= PseudoInv4(S);

                    // K = P H^T S^-1
                    double[,] PHT = MatMat9x9x4(Pp, HT);
                    double[,] K   = MatMat9x4(PHT, Sinv);

                    // posterior error state
                    double[] Ki = MatVec9x4(K, innov);
                    double[] pest = new double[9];
                    for (int c=0;c<9;c++) pest[c]=pe1[c]+Ki[c];
                    SetRowN(postErr, i+1, pest);

                    // Joseph form covariance
                    double[,] KH   = MatMat9x4x9(K, H);
                    double[,] IKH  = Sub9(Eye9(), KH);
                    double[,] covAdj = MatMat9(IKH, MatMat9(Pp, Transpose9(IKH)));
                    // Joseph form: K·R·K^T — MatMat9x4_4x9 returns full [9,9] product
                    double[,] KRKt  = MatMat9x4_4x9(measNoise, Transpose9x4(K));
                    double[,] postCovI = Add9(covAdj, KRKt);
                    SetSlice9(postCov, i+1, postCovI);
                }
                else
                {
                    SetRowN(postErr, i+1, RowN(priorErr, i+1));
                    SetSlice9(postCov, i+1, Slice9(priorCov, i+1));
                }
            }
            return (priorCov, postCov, priorErr, postErr, stateTransitions, positions, velocities, orientations);
        }

        // =========================================================================
        // Backward pass — mirrors _rts_kalman_backward_pass
        // =========================================================================
        private (double[,] corrErr, double[,,] corrCov) BackwardPass(
            double[,,] priorCov, double[,,] postCov,
            double[,] priorErr, double[,] postErr,
            double[,,] stateTransitions, int N)
        {
            double[,]  corrErr = new double[N+1, 9];
            double[,,] corrCov = new double[N+1, 9, 9];

            // Init with last posterior
            SetRowN(corrErr, N, RowN(postErr, N));
            SetSlice9(corrCov, N, Slice9(postCov, N));

            for (int i = N-1; i >= 0; i--)
            {
                double[,] Fi  = GetSlice(stateTransitions, i);
                double[,] Pc  = Slice9(postCov, i);
                double[,] Pp1 = Slice9(priorCov, i+1);
                double[,] Pp1inv = Inv9(Pp1);

                // G = Pc * F^T * Pp1^-1
                double[,] G = MatMat9(Pc, MatMat9(Transpose9(Fi), Pp1inv));

                // corrected error state
                double[] diff = new double[9];
                double[] ce1 = RowN(corrErr, i+1);
                double[] pe1 = RowN(priorErr, i+1);
                for (int c=0;c<9;c++) diff[c]=ce1[c]-pe1[c];
                double[] Gd = MatVec9(G, diff);
                double[] po = RowN(postErr, i);
                double[] ce = new double[9];
                for (int c=0;c<9;c++) ce[c]=po[c]+Gd[c];
                SetRowN(corrErr, i, ce);

                // corrected covariance
                double[,] Cc1 = Slice9(corrCov, i+1);
                double[,] diffCov = Sub9(Cc1, Pp1);
                double[,] cc = Add9(Pc, MatMat9(G, MatMat9(diffCov, Transpose9(G))));
                SetSlice9(corrCov, i, cc);
            }
            return (corrErr, corrCov);
        }

        // =========================================================================
        // Correction pass — mirrors _rts_kalman_correction_pass
        // =========================================================================
        private static (double[,] pos, double[,] vel, double[,] ori) CorrectionPass(
            double[,] positions, double[,] velocities, double[,] orientations, double[,] corrErr)
        {
            int N = positions.GetLength(0);
            for (int i = 0; i < N; i++)
            {
                for (int c=0;c<3;c++) positions[i,c]  -= corrErr[i,c];
                for (int c=0;c<3;c++) velocities[i,c] -= corrErr[i,3+c];
                double[] rotCorr = QuatFromRotVec(new[]{corrErr[i,6],corrErr[i,7],corrErr[i,8]});
                double[] q = Row(orientations, i);
                double[] qNew = QuatMul(rotCorr, q); QNorm(ref qNew);
                SetRow(orientations, i, qNew);
            }
            return (positions, velocities, orientations);
        }

        // =========================================================================
        // Full pipeline — mirrors rts_kalman_update_series
        // =========================================================================
        private (double[,] pos, double[,] vel, double[,] ori, double[,,] cov) RtsKalmanUpdateSeries(
            double[,] acc, double[,] gyro, double[] q0, double sampHz,
            double[,] measNoise, double[,] processNoise, bool[] zupts)
        {
            int N = acc.GetLength(0);
            var (priorCov,postCov,priorErr,postErr,stTrans,pos,vel,ori) =
                ForwardPass(acc, gyro, q0, sampHz, measNoise, processNoise, zupts);
            var (corrErr, corrCov) = BackwardPass(priorCov, postCov, priorErr, postErr, stTrans, N);
            var (cp, cv, co) = CorrectionPass(pos, vel, ori, corrErr);
            return (cp, cv, co, corrCov);
        }

        // =========================================================================
        // Quaternion math (ports of gaitmap.utils.fast_quaternion_math)
        // xyzw convention matches gaitmap.
        // =========================================================================
        private static double[] QuatFromRotVec(double[] v)
        {
            double ang = Math.Sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
            if (ang < 1e-10) return new[]{0.0,0.0,0.0,1.0};
            double s = Math.Sin(ang/2)/ang;
            return new[]{v[0]*s, v[1]*s, v[2]*s, Math.Cos(ang/2)};
        }

        // QuatMul: q1*q2 (xyzw)
        private static double[] QuatMul(double[] q1, double[] q2)
        {
            double x1=q1[0],y1=q1[1],z1=q1[2],w1=q1[3];
            double x2=q2[0],y2=q2[1],z2=q2[2],w2=q2[3];
            return new[]
            {
                w1*x2+x1*w2+y1*z2-z1*y2,
                w1*y2-x1*z2+y1*w2+z1*x2,
                w1*z2+x1*y2-y1*x2+z1*w2,
                w1*w2-x1*x2-y1*y2-z1*z2
            };
        }

        private static void QNorm(ref double[] q)
        {
            double n=Math.Sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
            if(n>1e-12){q[0]/=n;q[1]/=n;q[2]/=n;q[3]/=n;}
        }

        // rotate_vector: q * v * q^-1 (xyzw)
        private static double[] RotateVector(double[] q, double[] v)
        {
            double x=q[0],y=q[1],z=q[2],w=q[3];
            double[,] R = new double[3,3]
            {
                {1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)},
                {2*(x*y+z*w),   1-2*(x*x+z*z),  2*(y*z-x*w)},
                {2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)}
            };
            return new[]{R[0,0]*v[0]+R[0,1]*v[1]+R[0,2]*v[2],
                         R[1,0]*v[0]+R[1,1]*v[1]+R[1,2]*v[2],
                         R[2,0]*v[0]+R[2,1]*v[1]+R[2,2]*v[2]};
        }

        // Skew-symmetric matrix
        private static double[,] Skew(double[] v)
            => new double[3,3]{{0,-v[2],v[1]},{v[2],0,-v[0]},{-v[1],v[0],0}};

        // =========================================================================
        // Linear algebra helpers (all inlined to avoid allocations)
        // =========================================================================
        private static double[] Row(double[,] m, int i)
        {
            int c = m.GetLength(1); double[] r = new double[c];
            for(int j=0;j<c;j++) r[j]=m[i,j]; return r;
        }
        private static void SetRow(double[,] m, int i, double[] v)
        { for(int j=0;j<v.Length;j++) m[i,j]=v[j]; }
        private static double[] RowN(double[,] m, int i)
        { double[] r=new double[9]; for(int j=0;j<9;j++) r[j]=m[i,j]; return r; }
        private static void SetRowN(double[,] m, int i, double[] v)
        { for(int j=0;j<9;j++) m[i,j]=v[j]; }

        private static double[,] Slice9(double[,,] m, int i)
        { var r=new double[9,9]; for(int a=0;a<9;a++) for(int b=0;b<9;b++) r[a,b]=m[i,a,b]; return r; }
        private static void SetSlice9(double[,,] m, int i, double[,] v)
        { for(int a=0;a<9;a++) for(int b=0;b<9;b++) m[i,a,b]=v[a,b]; }
        private static void CopySlice(double[,] src, double[,,] dst, int i)
        { for(int a=0;a<9;a++) for(int b=0;b<9;b++) dst[i,a,b]=src[a,b]; }
        private static double[,] GetSlice(double[,,] m, int i)
        { var r=new double[9,9]; for(int a=0;a<9;a++) for(int b=0;b<9;b++) r[a,b]=m[i,a,b]; return r; }

        private static double[,] Eye9() { var m=new double[9,9]; for(int i=0;i<9;i++) m[i,i]=1; return m; }
        private static double[,] Transpose9(double[,] m) { var r=new double[9,9]; for(int a=0;a<9;a++) for(int b=0;b<9;b++) r[a,b]=m[b,a]; return r; }
        private static double[,] Add9(double[,] a, double[,] b) { var r=new double[9,9]; for(int i=0;i<9;i++) for(int j=0;j<9;j++) r[i,j]=a[i,j]+b[i,j]; return r; }
        private static double[,] Sub9(double[,] a, double[,] b) { var r=new double[9,9]; for(int i=0;i<9;i++) for(int j=0;j<9;j++) r[i,j]=a[i,j]-b[i,j]; return r; }
        private static double[,] MatMat9(double[,] A, double[,] B)
        { var C=new double[9,9]; for(int i=0;i<9;i++) for(int k=0;k<9;k++) if(A[i,k]!=0) for(int j=0;j<9;j++) C[i,j]+=A[i,k]*B[k,j]; return C; }
        private static double[] MatVec9(double[,] A, double[] v)
        { var r=new double[9]; for(int i=0;i<9;i++) for(int k=0;k<9;k++) r[i]+=A[i,k]*v[k]; return r; }

        // 4x9 matrix ops
        private static double[] MatVec4x9(double[,] H, double[] v)
        { var r=new double[4]; for(int i=0;i<4;i++) for(int k=0;k<9;k++) r[i]+=H[i,k]*v[k]; return r; }
        private static double[,] Transpose4x9(double[,] H)
        { var r=new double[9,4]; for(int i=0;i<4;i++) for(int j=0;j<9;j++) r[j,i]=H[i,j]; return r; }
        private static double[,] Transpose9x4(double[,] K)
        { var r=new double[4,9]; for(int i=0;i<9;i++) for(int j=0;j<4;j++) r[j,i]=K[i,j]; return r; }
        private static double[,] MatMat4x9x9(double[,] H, double[,] P)
        { var r=new double[4,9]; for(int i=0;i<4;i++) for(int k=0;k<9;k++) if(H[i,k]!=0) for(int j=0;j<9;j++) r[i,j]+=H[i,k]*P[k,j]; return r; }
        private static double[,] MatMat4x9x4(double[,] HP, double[,] HT)
        { var r=new double[4,4]; for(int i=0;i<4;i++) for(int k=0;k<9;k++) for(int j=0;j<4;j++) r[i,j]+=HP[i,k]*HT[k,j]; return r; }
        private static double[,] Add4(double[,] a, double[,] b) { var r=new double[4,4]; for(int i=0;i<4;i++) for(int j=0;j<4;j++) r[i,j]=a[i,j]+b[i,j]; return r; }
        private static double[,] MatMat9x9x4(double[,] P, double[,] HT)
        { var r=new double[9,4]; for(int i=0;i<9;i++) for(int k=0;k<9;k++) if(P[i,k]!=0) for(int j=0;j<4;j++) r[i,j]+=P[i,k]*HT[k,j]; return r; }
        private static double[,] MatMat9x4(double[,] PHT, double[,] Sinv)
        { var r=new double[9,4]; for(int i=0;i<9;i++) for(int k=0;k<4;k++) for(int j=0;j<4;j++) r[i,j]+=PHT[i,k]*Sinv[k,j]; return r; }
        private static double[] MatVec9x4(double[,] K, double[] v)
        { var r=new double[9]; for(int i=0;i<9;i++) for(int k=0;k<4;k++) r[i]+=K[i,k]*v[k]; return r; }
        private static double[,] MatMat9x4x9(double[,] K, double[,] H)
        { var r=new double[9,9]; for(int i=0;i<9;i++) for(int k=0;k<4;k++) if(K[i,k]!=0) for(int j=0;j<9;j++) r[i,j]+=K[i,k]*H[k,j]; return r; }
        // K (9x4) * R4 (4x4) * K^T (4x9) → result (9x9)  [K R K^T term in Joseph form]
        private static double[,] MatMat9x4_4x9(double[,] R4, double[,] Kt)
        {
            // Kt is [4,9] (= K transposed), R4 is [4,4]
            // We need K·R4·K^T but we receive R4 and K^T
            // tmp[4,9] = R4(4x4) * Kt(4x9)
            var tmp = new double[4,9];
            for(int i=0;i<4;i++) for(int k=0;k<4;k++) if(R4[i,k]!=0) for(int j=0;j<9;j++) tmp[i,j]+=R4[i,k]*Kt[k,j];
            // result[9,9] = Kt^T(9x4) * tmp(4x9)
            var r = new double[9,9];
            for(int i=0;i<9;i++) for(int k=0;k<4;k++) for(int j=0;j<9;j++) r[i,j]+=Kt[k,i]*tmp[k,j];
            return r;
        }

        // Pseudo-inverse 4x4 via MathNet
        private static double[,] PseudoInv4(double[,] S)
        {
            var mat = DenseMatrix.OfArray(S);
            var inv = mat.PseudoInverse();
            var r = new double[4,4];
            for(int i=0;i<4;i++) for(int j=0;j<4;j++) r[i,j]=inv[i,j];
            return r;
        }

        // Inverse 9x9 via MathNet
        private static double[,] Inv9(double[,] M)
        {
            var mat = DenseMatrix.OfArray(M);
            try { var inv=mat.Inverse(); var r=new double[9,9]; for(int i=0;i<9;i++) for(int j=0;j<9;j++) r[i,j]=inv[i,j]; return r; }
            catch { var inv=mat.PseudoInverse(); var r=new double[9,9]; for(int i=0;i<9;i++) for(int j=0;j<9;j++) r[i,j]=inv[i,j]; return r; }
        }
    }
}
