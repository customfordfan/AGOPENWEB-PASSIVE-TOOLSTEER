// AgOpenWeb
// Copyright (C) 2024-2026 AgOpenWeb Contributors
// SPDX-License-Identifier: Apache-2.0

namespace AgOpenWeb.Models.ImplementSteer;

/// <summary>
/// Linkage coupling type between tractor and implement.
/// </summary>
public enum ImplementLinkageType
{
    /// <summary>Rigidly attached to the front 3-point hitch (no joint).</summary>
    FrontMounted = 0,

    /// <summary>Rigidly attached to the rear 3-point hitch (no joint).</summary>
    RearMounted = 1,

    /// <summary>Single articulated hitch joint (drawbar or semi-mounted trailing implement).</summary>
    Trailing = 2,

    /// <summary>Two articulated hitch joints (tow-between tank + trailing seeder/drill).</summary>
    TowBetweenTractor = 3
}

/// <summary>
/// Status and health of implement roll correction source.
/// </summary>
public enum ImplementRollSource
{
    /// <summary>Dedicated roll sensor fitted on the implement (IMU / dual antenna).</summary>
    Sensor = 0,

    /// <summary>Roll borrowed from the tractor's past track at this spatial location.</summary>
    BorrowedFromTractor = 1,

    /// <summary>No roll correction available.</summary>
    None = 2
}
