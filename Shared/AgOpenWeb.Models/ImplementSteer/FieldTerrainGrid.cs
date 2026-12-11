// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// A single logged ground-level terrain observation used to build a 2D field DEM.
/// </summary>
public readonly record struct TerrainElevationSample(
    double Easting,
    double Northing,
    double ElevationM,
    double HeadingRad = 0.0,
    double RollRad = 0.0,
    double PitchRad = 0.0,
    bool HasRoll = false,
    bool HasPitch = false,
    int FixQuality = 4)
{
    public static TerrainElevationSample FromGroundPoseRad(
        double easting,
        double northing,
        double elevationM,
        double headingRad,
        double rollRad,
        double pitchRad,
        int fixQuality = 4) =>
        new(easting, northing, elevationM, headingRad, rollRad, pitchRad, HasRoll: true, HasPitch: true, fixQuality);

    public static TerrainElevationSample FromGroundPoseDeg(
        double easting,
        double northing,
        double elevationM,
        double headingDeg,
        double rollDeg,
        double pitchDeg,
        int fixQuality = 4) =>
        new(
            easting,
            northing,
            elevationM,
            headingDeg * (Math.PI / 180.0),
            rollDeg * (Math.PI / 180.0),
            pitchDeg * (Math.PI / 180.0),
            HasRoll: true,
            HasPitch: true,
            fixQuality);

    public static TerrainElevationSample FromElevationCsvRow(
        double easting,
        double northing,
        double elevationM,
        double headingDeg,
        double rollDeg,
        int fixQuality = 4) =>
        new(
            easting,
            northing,
            elevationM,
            headingDeg * (Math.PI / 180.0),
            rollDeg * (Math.PI / 180.0),
            PitchRad: 0.0,
            HasRoll: true,
            HasPitch: false,
            fixQuality);

    public static TerrainElevationSample FromPointOnly(
        double easting,
        double northing,
        double elevationM,
        int fixQuality = 4) =>
        new(easting, northing, elevationM, FixQuality: fixQuality);
}

/// <summary>
/// Configuration parameters for constructing a <see cref="FieldTerrainGrid"/>.
/// </summary>
public sealed record FieldTerrainGridOptions
{
    /// <summary>Grid cell spacing in meters (default 2.0 m).</summary>
    public double CellSizeM { get; init; } = 2.0;

    /// <summary>Neighborhood search radius in meters for smooth Hermite/Taylor reconstruction.</summary>
    public double SearchRadiusM { get; init; } = 14.0;

    /// <summary>Maximum distance from a logged point for a grid cell to be considered mapped.</summary>
    public double MaxCoverageDistanceM { get; init; } = 10.0;

    /// <summary>Kernel smoothing scale in meters (if &lt;= 0, defaults to 0.75 * CellSizeM).</summary>
    public double SmoothingLengthM { get; init; } = 0.0;

    /// <summary>Minimum GPS fix quality required to include a sample (default 1 = any valid fix; 4 = RTK fixed).</summary>
    public int MinFixQuality { get; init; } = 1;

    /// <summary>Maximum plausible terrain slope magnitude tan(angle) when fitting local gradients.</summary>
    public double MaxPlausibleSlopeTan { get; init; } = 1.0; // 45 deg
}

/// <summary>
/// Extends <see cref="ITerrainSurface"/> with spatial coverage awareness for mapped vs. unmapped field areas.
/// </summary>
public interface ITerrainGridSurface : ITerrainSurface
{
    int SourcePointCount { get; }
    int CoveredCellCount { get; }
    double CellSizeM { get; }

    /// <summary>Returns true if the terrain map has valid spatial coverage at (easting, northing).</summary>
    bool HasCoverageAt(double easting, double northing);

    /// <summary>Queries ground elevation if (easting, northing) lies within mapped coverage.</summary>
    bool TryGetElevation(double easting, double northing, out double elevationM);

    /// <summary>Queries elevation, cross-slope, and longitudinal grade along headingRad if within mapped coverage.</summary>
    bool TryGetSlopeAt(double easting, double northing, double headingRad, out GroundSlope slope);
}

/// <summary>
/// Fast, zero-allocation 2D Digital Elevation Model (DEM) built from logged ground-level
/// tractor elevation samples (Easting, Northing, Elevation, Roll, Pitch).
/// Uses compactly supported Hermite/Taylor reconstruction to eliminate inter-pass stair-stepping
/// and precomputes grid gradients for O(1) bilinear queries.
/// </summary>
public sealed class FieldTerrainGrid : ITerrainGridSurface
{
    private const string ElevationCsvFileName = "elevation.csv";
    private const int MaxAxisCells = 4096;

    public static readonly FieldTerrainGrid Empty = new();

    private readonly double _originE;
    private readonly double _originN;
    private readonly double _cellSizeM;
    private readonly double _invCellSizeM;
    private readonly int _cols;
    private readonly int _rows;
    private readonly double[] _elevation;
    private readonly double[] _dzDe;
    private readonly double[] _dzDn;
    private readonly bool[] _covered;

    public int SourcePointCount { get; }
    public int CoveredCellCount { get; }
    public double CellSizeM => _cellSizeM;
    public int Cols => _cols;
    public int Rows => _rows;
    public double MinEasting => _originE;
    public double MinNorthing => _originN;
    public double MaxEasting => _cols > 0 ? _originE + (_cols - 1) * _cellSizeM : 0.0;
    public double MaxNorthing => _rows > 0 ? _originN + (_rows - 1) * _cellSizeM : 0.0;
    public double MappedAreaSqM => CoveredCellCount * _cellSizeM * _cellSizeM;

    private FieldTerrainGrid()
    {
        _cellSizeM = 2.0;
        _invCellSizeM = 0.5;
        _elevation = Array.Empty<double>();
        _dzDe = Array.Empty<double>();
        _dzDn = Array.Empty<double>();
        _covered = Array.Empty<bool>();
    }

    private FieldTerrainGrid(
        double originE,
        double originN,
        double cellSizeM,
        int cols,
        int rows,
        double[] elevation,
        double[] dzDe,
        double[] dzDn,
        bool[] covered,
        int sourcePointCount,
        int coveredCellCount)
    {
        _originE = originE;
        _originN = originN;
        _cellSizeM = cellSizeM;
        _invCellSizeM = 1.0 / cellSizeM;
        _cols = cols;
        _rows = rows;
        _elevation = elevation;
        _dzDe = dzDe;
        _dzDn = dzDn;
        _covered = covered;
        SourcePointCount = sourcePointCount;
        CoveredCellCount = coveredCellCount;
    }

    /// <summary>
    /// Builds a 2D terrain grid from logged ground-level elevation samples.
    /// </summary>
    public static FieldTerrainGrid FromPoints(
        IEnumerable<TerrainElevationSample> samples,
        FieldTerrainGridOptions? options = null)
    {
        ArgumentNullException.ThrowIfNull(samples);
        options ??= new FieldTerrainGridOptions();

        double cellSize = Math.Max(0.25, options.CellSizeM);
        double searchRadius = Math.Max(cellSize * 1.5, options.SearchRadiusM);
        double maxCovDist = Math.Clamp(options.MaxCoverageDistanceM, cellSize, searchRadius);
        double maxSlopeTan = Math.Max(0.05, options.MaxPlausibleSlopeTan);

        var valid = new List<TerrainElevationSample>();
        double minE = double.MaxValue, maxE = double.MinValue;
        double minN = double.MaxValue, maxN = double.MinValue;

        foreach (var s in samples)
        {
            if (s.FixQuality < options.MinFixQuality ||
                !double.IsFinite(s.Easting) ||
                !double.IsFinite(s.Northing) ||
                !double.IsFinite(s.ElevationM))
            {
                continue;
            }

            valid.Add(s);
            if (s.Easting < minE) minE = s.Easting;
            if (s.Easting > maxE) maxE = s.Easting;
            if (s.Northing < minN) minN = s.Northing;
            if (s.Northing > maxN) maxN = s.Northing;
        }

        if (valid.Count == 0)
        {
            return Empty;
        }

        double pad = maxCovDist;
        double spanE = (maxE - minE) + 2.0 * pad;
        double spanN = (maxN - minN) + 2.0 * pad;

        // Guard memory if bounding box is extraordinarily large
        double maxSpan = Math.Max(spanE, spanN);
        if (maxSpan / cellSize + 1 > MaxAxisCells)
        {
            cellSize = maxSpan / (MaxAxisCells - 1);
            searchRadius = Math.Max(searchRadius, cellSize * 2.0);
            maxCovDist = Math.Max(maxCovDist, cellSize * 1.25);
        }

        double originE = minE - pad;
        double originN = minN - pad;
        int cols = Math.Max(2, (int)Math.Ceiling(spanE / cellSize) + 1);
        int rows = Math.Max(2, (int)Math.Ceiling(spanN / cellSize) + 1);

        double sigma = options.SmoothingLengthM > 0.0 ? options.SmoothingLengthM : (0.75 * cellSize);
        double sigmaSq = sigma * sigma;
        double rSq = searchRadius * searchRadius;
        double maxCovSq = maxCovDist * maxCovDist;

        // Build spatial bucket index over valid samples
        double bucketSize = Math.Max(cellSize, searchRadius * 0.5);
        double invBucket = 1.0 / bucketSize;
        var buckets = new Dictionary<long, List<int>>(valid.Count / 2 + 16);

        for (int i = 0; i < valid.Count; i++)
        {
            int bx = (int)Math.Floor((valid[i].Easting - originE) * invBucket);
            int by = (int)Math.Floor((valid[i].Northing - originN) * invBucket);
            long key = PackKey(bx, by);
            if (!buckets.TryGetValue(key, out var list))
            {
                list = new List<int>(8);
                buckets[key] = list;
            }
            list.Add(i);
        }

        // Step 1: Resolve world-frame gradients (gE, gN) at every sample point
        int count = valid.Count;
        var sampleGe = new double[count];
        var sampleGn = new double[count];
        int bucketSpan = (int)Math.Ceiling(searchRadius * invBucket);

        for (int i = 0; i < count; i++)
        {
            var s = valid[i];
            if (s.HasRoll && s.HasPitch)
            {
                var (ge, gn) = GroundSlope.ToWorldGradient(s.HeadingRad, s.RollRad, s.PitchRad);
                sampleGe[i] = Math.Clamp(ge, -maxSlopeTan, maxSlopeTan);
                sampleGn[i] = Math.Clamp(gn, -maxSlopeTan, maxSlopeTan);
            }
            else if (s.HasRoll)
            {
                // Roll gives exact lateral gradient; fit longitudinal gradient along heading from nearby points
                double sinH = Math.Sin(s.HeadingRad);
                double cosH = Math.Cos(s.HeadingRad);
                double sRight = Math.Clamp(-Math.Tan(s.RollRad), -maxSlopeTan, maxSlopeTan);

                double numFwd = 0.0;
                double denFwd = 0.0;
                int bx0 = (int)Math.Floor((s.Easting - originE) * invBucket);
                int by0 = (int)Math.Floor((s.Northing - originN) * invBucket);

                for (int dy = -bucketSpan; dy <= bucketSpan; dy++)
                {
                    for (int dx = -bucketSpan; dx <= bucketSpan; dx++)
                    {
                        if (!buckets.TryGetValue(PackKey(bx0 + dx, by0 + dy), out var cellList)) continue;
                        for (int idx = 0; idx < cellList.Count; idx++)
                        {
                            int j = cellList[idx];
                            if (j == i) continue;

                            var nb = valid[j];
                            double de = nb.Easting - s.Easting;
                            double dn = nb.Northing - s.Northing;
                            double dSq = de * de + dn * dn;
                            if (dSq <= 1e-6 || dSq >= rSq) continue;

                            double w = 1.0 / (dSq + sigmaSq);
                            double dFwd = de * sinH + dn * cosH;
                            double dRight = de * cosH - dn * sinH;
                            double dzRes = (nb.ElevationM - s.ElevationM) - sRight * dRight;

                            numFwd += w * dFwd * dzRes;
                            denFwd += w * dFwd * dFwd;
                        }
                    }
                }

                double sFwd = denFwd > 1e-4
                    ? Math.Clamp(numFwd / (denFwd + 1e-4), -maxSlopeTan, maxSlopeTan)
                    : 0.0;

                sampleGe[i] = sFwd * sinH + sRight * cosH;
                sampleGn[i] = sFwd * cosH - sRight * sinH;
            }
            else
            {
                // Pure (E, N, Z) point: fit regularized 2D local plane
                double sEE = 0.0, sEN = 0.0, sNN = 0.0, sEZ = 0.0, sNZ = 0.0;
                int bx0 = (int)Math.Floor((s.Easting - originE) * invBucket);
                int by0 = (int)Math.Floor((s.Northing - originN) * invBucket);

                for (int dy = -bucketSpan; dy <= bucketSpan; dy++)
                {
                    for (int dx = -bucketSpan; dx <= bucketSpan; dx++)
                    {
                        if (!buckets.TryGetValue(PackKey(bx0 + dx, by0 + dy), out var cellList)) continue;
                        for (int idx = 0; idx < cellList.Count; idx++)
                        {
                            int j = cellList[idx];
                            if (j == i) continue;

                            var nb = valid[j];
                            double de = nb.Easting - s.Easting;
                            double dn = nb.Northing - s.Northing;
                            double dSq = de * de + dn * dn;
                            if (dSq <= 1e-6 || dSq >= rSq) continue;

                            double w = 1.0 / (dSq + sigmaSq);
                            double dz = nb.ElevationM - s.ElevationM;
                            sEE += w * de * de;
                            sEN += w * de * dn;
                            sNN += w * dn * dn;
                            sEZ += w * de * dz;
                            sNZ += w * dn * dz;
                        }
                    }
                }

                const double reg = 1e-3;
                double a11 = sEE + reg;
                double a22 = sNN + reg;
                double det = a11 * a22 - sEN * sEN;
                if (det > 1e-8)
                {
                    double ge = (a22 * sEZ - sEN * sNZ) / det;
                    double gn = (a11 * sNZ - sEN * sEZ) / det;
                    sampleGe[i] = Math.Clamp(ge, -maxSlopeTan, maxSlopeTan);
                    sampleGn[i] = Math.Clamp(gn, -maxSlopeTan, maxSlopeTan);
                }
            }
        }

        // Step 2: Reconstruct grid node elevations via compactly supported Hermite/Taylor Shepard kernel
        int totalCells = rows * cols;
        var elevation = new double[totalCells];
        var fallbackGe = new double[totalCells];
        var fallbackGn = new double[totalCells];
        var covered = new bool[totalCells];
        int coveredCount = 0;

        for (int r = 0; r < rows; r++)
        {
            double nodeN = originN + r * cellSize;
            int by0 = (int)Math.Floor((nodeN - originN) * invBucket);
            int rowOffset = r * cols;

            for (int c = 0; c < cols; c++)
            {
                double nodeE = originE + c * cellSize;
                int bx0 = (int)Math.Floor((nodeE - originE) * invBucket);

                double wSum = 0.0;
                double zWeighted = 0.0;
                double geWeighted = 0.0;
                double gnWeighted = 0.0;
                double minDistSq = double.MaxValue;

                for (int dy = -bucketSpan; dy <= bucketSpan; dy++)
                {
                    for (int dx = -bucketSpan; dx <= bucketSpan; dx++)
                    {
                        if (!buckets.TryGetValue(PackKey(bx0 + dx, by0 + dy), out var cellList)) continue;

                        for (int idx = 0; idx < cellList.Count; idx++)
                        {
                            int k = cellList[idx];
                            var s = valid[k];
                            double de = nodeE - s.Easting;
                            double dn = nodeN - s.Northing;
                            double dSq = de * de + dn * dn;

                            if (dSq < minDistSq) minDistSq = dSq;
                            if (dSq >= rSq) continue;

                            double taper = 1.0 - (dSq / rSq);
                            double denom = dSq + sigmaSq;
                            double w = (taper * taper) / (denom * denom);

                            double zPred = s.ElevationM + sampleGe[k] * de + sampleGn[k] * dn;
                            wSum += w;
                            zWeighted += w * zPred;
                            geWeighted += w * sampleGe[k];
                            gnWeighted += w * sampleGn[k];
                        }
                    }
                }

                int cellIdx = rowOffset + c;
                if (wSum > 0.0 && minDistSq <= maxCovSq)
                {
                    double invW = 1.0 / wSum;
                    elevation[cellIdx] = zWeighted * invW;
                    fallbackGe[cellIdx] = geWeighted * invW;
                    fallbackGn[cellIdx] = gnWeighted * invW;
                    covered[cellIdx] = true;
                    coveredCount++;
                }
            }
        }

        // Step 3: Precompute node gradients using central finite differences over covered neighbors
        var dzDe = new double[totalCells];
        var dzDn = new double[totalCells];
        double invTwoCell = 0.5 / cellSize;
        double invOneCell = 1.0 / cellSize;

        for (int r = 0; r < rows; r++)
        {
            int rowOffset = r * cols;
            for (int c = 0; c < cols; c++)
            {
                int idx = rowOffset + c;
                if (!covered[idx]) continue;

                // Easting derivative
                bool hasLeft = c > 0 && covered[idx - 1];
                bool hasRight = c < cols - 1 && covered[idx + 1];
                if (hasLeft && hasRight)
                {
                    dzDe[idx] = (elevation[idx + 1] - elevation[idx - 1]) * invTwoCell;
                }
                else if (hasRight)
                {
                    dzDe[idx] = (elevation[idx + 1] - elevation[idx]) * invOneCell;
                }
                else if (hasLeft)
                {
                    dzDe[idx] = (elevation[idx] - elevation[idx - 1]) * invOneCell;
                }
                else
                {
                    dzDe[idx] = fallbackGe[idx];
                }

                // Northing derivative
                bool hasDown = r > 0 && covered[idx - cols];
                bool hasUp = r < rows - 1 && covered[idx + cols];
                if (hasDown && hasUp)
                {
                    dzDn[idx] = (elevation[idx + cols] - elevation[idx - cols]) * invTwoCell;
                }
                else if (hasUp)
                {
                    dzDn[idx] = (elevation[idx + cols] - elevation[idx]) * invOneCell;
                }
                else if (hasDown)
                {
                    dzDn[idx] = (elevation[idx] - elevation[idx - cols]) * invOneCell;
                }
                else
                {
                    dzDn[idx] = fallbackGn[idx];
                }
            }
        }

        return new FieldTerrainGrid(
            originE,
            originN,
            cellSize,
            cols,
            rows,
            elevation,
            dzDe,
            dzDn,
            covered,
            valid.Count,
            coveredCount);
    }

    /// <summary>
    /// Parses elevation samples from CSV text matching the field elevation log format:
    /// latitude,longitude,elevation,fixQuality,easting,northing,heading,roll[,pitch]
    /// </summary>
    public static FieldTerrainGrid FromElevationCsv(string csvContent, FieldTerrainGridOptions? options = null)
    {
        if (string.IsNullOrWhiteSpace(csvContent))
        {
            return Empty;
        }

        var samples = new List<TerrainElevationSample>();
        using var reader = new StringReader(csvContent);
        string? line;
        while ((line = reader.ReadLine()) != null)
        {
            ReadOnlySpan<char> span = line.AsSpan().Trim();
            if (span.IsEmpty || span.StartsWith("latitude", StringComparison.OrdinalIgnoreCase))
            {
                continue;
            }

            if (TryParseCsvLine(span, out var sample))
            {
                samples.Add(sample);
            }
        }

        return FromPoints(samples, options);
    }

    /// <summary>
    /// Loads a <see cref="FieldTerrainGrid"/> from elevation.csv in the specified field directory,
    /// returning <see cref="Empty"/> if the file does not exist.
    /// </summary>
    public static FieldTerrainGrid LoadFromFieldDirectory(string fieldDirectory, FieldTerrainGridOptions? options = null)
    {
        if (string.IsNullOrWhiteSpace(fieldDirectory))
        {
            return Empty;
        }

        string path = Path.Combine(fieldDirectory, ElevationCsvFileName);
        if (!File.Exists(path))
        {
            return Empty;
        }

        return FromElevationCsv(File.ReadAllText(path), options);
    }

    public bool HasCoverageAt(double easting, double northing)
    {
        return TryInterpolateInternal(easting, northing, out _, out _, out _);
    }

    public bool TryGetElevation(double easting, double northing, out double elevationM)
    {
        return TryInterpolateInternal(easting, northing, out elevationM, out _, out _);
    }

    public bool TryGetSlopeAt(double easting, double northing, double headingRad, out GroundSlope slope)
    {
        if (TryInterpolateInternal(easting, northing, out double elev, out double ge, out double gn))
        {
            slope = GroundSlope.FromGradient(elev, ge, gn, headingRad);
            return true;
        }

        slope = GroundSlope.Flat;
        return false;
    }

    public double GetElevation(double easting, double northing)
    {
        return TryInterpolateInternal(easting, northing, out double elev, out _, out _) ? elev : 0.0;
    }

    public GroundSlope GetSlopeAt(double easting, double northing, double headingRad)
    {
        return TryGetSlopeAt(easting, northing, headingRad, out var slope) ? slope : GroundSlope.Flat;
    }

    private bool TryInterpolateInternal(
        double easting,
        double northing,
        out double elev,
        out double ge,
        out double gn)
    {
        if (_cols < 2 || _rows < 2 || !double.IsFinite(easting) || !double.IsFinite(northing))
        {
            elev = 0.0;
            ge = 0.0;
            gn = 0.0;
            return false;
        }

        double fx = (easting - _originE) * _invCellSizeM;
        double fy = (northing - _originN) * _invCellSizeM;

        if (fx < 0.0 || fy < 0.0)
        {
            elev = 0.0;
            ge = 0.0;
            gn = 0.0;
            return false;
        }

        int c0 = (int)fx;
        int r0 = (int)fy;

        // Clamp right on exact upper grid border
        if (c0 == _cols - 1 && fx <= _cols - 1 + 1e-9) c0 = _cols - 2;
        if (r0 == _rows - 1 && fy <= _rows - 1 + 1e-9) r0 = _rows - 2;

        if ((uint)c0 >= (uint)(_cols - 1) || (uint)r0 >= (uint)(_rows - 1))
        {
            elev = 0.0;
            ge = 0.0;
            gn = 0.0;
            return false;
        }

        double u = Math.Clamp(fx - c0, 0.0, 1.0);
        double v = Math.Clamp(fy - r0, 0.0, 1.0);

        int i00 = r0 * _cols + c0;
        int i10 = i00 + 1;
        int i01 = i00 + _cols;
        int i11 = i01 + 1;

        bool cov00 = _covered[i00];
        bool cov10 = _covered[i10];
        bool cov01 = _covered[i01];
        bool cov11 = _covered[i11];

        double w00 = (1.0 - u) * (1.0 - v);
        double w10 = u * (1.0 - v);
        double w01 = (1.0 - u) * v;
        double w11 = u * v;

        // Fast path: all 4 surrounding grid nodes are covered
        if (cov00 && cov10 && cov01 && cov11)
        {
            elev = w00 * _elevation[i00] + w10 * _elevation[i10] + w01 * _elevation[i01] + w11 * _elevation[i11];
            ge = w00 * _dzDe[i00] + w10 * _dzDe[i10] + w01 * _dzDe[i01] + w11 * _dzDe[i11];
            gn = w00 * _dzDn[i00] + w10 * _dzDn[i10] + w01 * _dzDn[i01] + w11 * _dzDn[i11];
            return true;
        }

        // Partial boundary cell: blend covered corners if query falls close enough to covered support
        if (!cov00) w00 = 0.0;
        if (!cov10) w10 = 0.0;
        if (!cov01) w01 = 0.0;
        if (!cov11) w11 = 0.0;

        double wTotal = w00 + w10 + w01 + w11;
        if (wTotal < 0.25)
        {
            elev = 0.0;
            ge = 0.0;
            gn = 0.0;
            return false;
        }

        double invW = 1.0 / wTotal;
        elev = (w00 * _elevation[i00] + w10 * _elevation[i10] + w01 * _elevation[i01] + w11 * _elevation[i11]) * invW;
        ge = (w00 * _dzDe[i00] + w10 * _dzDe[i10] + w01 * _dzDe[i01] + w11 * _dzDe[i11]) * invW;
        gn = (w00 * _dzDn[i00] + w10 * _dzDn[i10] + w01 * _dzDn[i01] + w11 * _dzDn[i11]) * invW;
        return true;
    }

    private static bool TryParseCsvLine(ReadOnlySpan<char> line, out TerrainElevationSample sample)
    {
        sample = default;
        Span<Range> ranges = stackalloc Range[10];
        int fieldCount = line.Split(ranges, ',');
        if (fieldCount < 8)
        {
            return false;
        }

        var style = NumberStyles.Float | NumberStyles.AllowLeadingSign;
        var inv = CultureInfo.InvariantCulture;

        if (!double.TryParse(line[ranges[2]].Trim(), style, inv, out double elevation) ||
            !int.TryParse(line[ranges[3]].Trim(), NumberStyles.Integer, inv, out int fixQuality) ||
            !double.TryParse(line[ranges[4]].Trim(), style, inv, out double easting) ||
            !double.TryParse(line[ranges[5]].Trim(), style, inv, out double northing) ||
            !double.TryParse(line[ranges[6]].Trim(), style, inv, out double headingDeg) ||
            !double.TryParse(line[ranges[7]].Trim(), style, inv, out double rollDeg))
        {
            return false;
        }

        if (fieldCount >= 9 && double.TryParse(line[ranges[8]].Trim(), style, inv, out double pitchDeg))
        {
            sample = TerrainElevationSample.FromGroundPoseDeg(
                easting, northing, elevation, headingDeg, rollDeg, pitchDeg, fixQuality);
        }
        else
        {
            sample = TerrainElevationSample.FromElevationCsvRow(
                easting, northing, elevation, headingDeg, rollDeg, fixQuality);
        }

        return true;
    }

    private static long PackKey(int bx, int by) => ((long)bx << 32) | (uint)by;
}
