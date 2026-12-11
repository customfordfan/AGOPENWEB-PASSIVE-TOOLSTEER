// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// Physical parameters governing side-slip for tractor rear axle or towed implement bodies.
/// Slip formula (Cariou et al. 2010):
/// beta = k_g * sin(gamma_cross) + k_c * v^2 * kappa + k_p * sin(gamma_grade) * sin(gamma_cross) + bias
/// </summary>
public sealed record SlipParameters
{
    /// <summary>Gravity side-hill slip coefficient (rad per unit sin cross-slope).</summary>
    public double Kg { get; init; } = 0.35;

    /// <summary>Centrifugal / curvature lateral pull coefficient (s^2 / m).</summary>
    public double Kc { get; init; } = 0.015;

    /// <summary>Downhill push interaction coefficient (amplifies side-hill slip when descending).</summary>
    public double Kp { get; init; } = 0.40;

    /// <summary>Hidden soil bias / draft asymmetry (radians).</summary>
    public double SoilBias { get; init; } = 0.0;

    /// <summary>
    /// Tire and opener lateral stiffness factor (1.0 = nominal firm soil; &lt; 1.0 = loose/sandy soil, higher slip).
    /// </summary>
    public double SoilStiffness { get; init; } = 1.0;

    /// <summary>
    /// Default nominal parameters for a trailing implement in loam soil.
    /// </summary>
    public static readonly SlipParameters NominalTrailingTool = new()
    {
        Kg = 0.35,
        Kc = 0.015,
        Kp = 0.40,
        SoilBias = 0.0,
        SoilStiffness = 1.0
    };

    /// <summary>
    /// Default nominal parameters for tractor rear axle crabbing in loam soil.
    /// Tractor rear axle has greater vertical weight and dual/wide tires, so sideslip is lower.
    /// </summary>
    public static readonly SlipParameters NominalTractorRear = new()
    {
        Kg = 0.18,
        Kc = 0.008,
        Kp = 0.20,
        SoilBias = 0.0,
        SoilStiffness = 1.0
    };

    /// <summary>
    /// Parameters for loose sandy ground (lower stiffness, higher slip).
    /// </summary>
    public static readonly SlipParameters SandyGround = new()
    {
        Kg = 0.55,
        Kc = 0.025,
        Kp = 0.60,
        SoilBias = 0.0,
        SoilStiffness = 0.65
    };
}

/// <summary>
/// Pure physics calculator for implement and tractor sideslip and steering efficiency.
/// </summary>
public static class ImplementSlipPhysics
{
    /// <summary>
    /// Calculates the lateral sideslip angle beta (in radians) from ground slopes, curvature, speed, and slip coefficients.
    /// Positive beta corresponds to sliding to the right (downhill on positive cross slope).
    /// </summary>
    /// <param name="params">Slip coefficients.</param>
    /// <param name="crossSlopeRad">Ground cross slope (+ falling right).</param>
    /// <param name="gradeRad">Ground longitudinal grade (+ climbing uphill, - downhill).</param>
    /// <param name="speedMs">Forward travel speed in m/s.</param>
    /// <param name="curvature">Signed path curvature kappa in 1/m (+ right curve, - left curve).</param>
    /// <returns>Sideslip angle beta in radians.</returns>
    public static double CalculateSlipAngle(
        SlipParameters @params,
        double crossSlopeRad,
        double gradeRad,
        double speedMs,
        double curvature)
    {
        double stiffness = Math.Max(0.1, @params.SoilStiffness);

        // 1. Gravity side slope pull: pulls down the slope (+ right)
        double sinCross = Math.Sin(crossSlopeRad);
        double gravitySlip = (@params.Kg / stiffness) * sinCross;

        // 2. Curvature centrifugal lateral pull:
        // In a right curve (curvature > 0), centrifugal force acts leftward (-), pulling the implement outward.
        // In a left curve (curvature < 0), centrifugal force acts rightward (+).
        double curveSlip = -(@params.Kc / stiffness) * (speedMs * speedMs) * curvature;

        // 3. Downhill push interaction:
        // When traveling downhill (gradeRad < 0), forward weight transfer / hitch thrust amplifies
        // downhill side sliding.
        double sinGrade = Math.Sin(gradeRad);
        // If sinGrade < 0 (downhill), -sinGrade > 0: adds to gravity slide in direction of sinCross
        double downhillPush = 0.0;
        if (sinGrade < 0.0)
        {
            downhillPush = (@params.Kp / stiffness) * (-sinGrade) * sinCross;
        }

        // 4. Hidden soil bias (constant offset / draft asymmetry)
        double bias = @params.SoilBias;

        double totalSlip = gravitySlip + curveSlip + downhillPush + bias;

        // Physical clamping: sideslip angle cannot exceed +/- 45 degrees (+/- 0.785 rad) in realistic field operations
        return Math.Clamp(totalSlip, -0.785398, 0.785398);
    }

    /// <summary>
    /// Calculates tractor steering slip ratio eta = r_measured / (v * tan(delta) / L).
    /// Returns 1.0 on solid ground, &lt; 1.0 on loose ground / sand (e.g. 0.8 for 20% less turn).
    /// </summary>
    /// <param name="measuredYawRateRadS">Actual tractor yaw rate in rad/s.</param>
    /// <param name="speedMs">Vehicle speed in m/s.</param>
    /// <param name="wheelAngleRad">Actual front wheel angle in radians.</param>
    /// <param name="wheelbaseM">Wheelbase in meters.</param>
    /// <returns>Steering efficiency ratio eta (clamped to [0.1, 1.5]).</returns>
    public static double CalculateSteeringEfficiency(
        double measuredYawRateRadS,
        double speedMs,
        double wheelAngleRad,
        double wheelbaseM)
    {
        if (speedMs < 0.5 || Math.Abs(wheelbaseM) < 0.1) return 1.0;

        double kinematicYawRate = (speedMs / wheelbaseM) * Math.Tan(wheelAngleRad);
        if (Math.Abs(kinematicYawRate) < 0.026) // ~1.5 deg/s threshold from plan
        {
            return 1.0; // below measurable threshold; hold nominal
        }

        double eta = measuredYawRateRadS / kinematicYawRate;
        return Math.Clamp(eta, 0.1, 1.5);
    }
}
