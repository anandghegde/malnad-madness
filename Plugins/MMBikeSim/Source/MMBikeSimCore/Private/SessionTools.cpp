#include "SessionTools.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>

namespace mm::sim {

namespace {

// Crockford Base32 alphabet (unambiguous: omits I, L, O, U)
constexpr char kBase32Alphabet[33] = "0123456789ABCDEFGHJKMNPQRSTVWXYZ";

int DecodeBase32Char(char Ch) {
    const unsigned char U = static_cast<unsigned char>(Ch);
    const char Upper = static_cast<char>(std::toupper(U));
    for (int i = 0; i < 32; ++i) {
        if (kBase32Alphabet[i] == Upper) return i;
    }
    return -1;
}

uint32_t ComputeLineChecksum4(uint32_t Payload26) {
    uint32_t Acc = 0x5u;
    for (int shift = 0; shift < 26; shift += 4) {
        Acc ^= ((Payload26 >> shift) & 0xFu);
    }
    return Acc & 0xFu;
}

} // namespace

// ===================== Session Markers & Line Codes =====================

FSessionMarker DropSessionMarker(const FSimState& State) {
    FSessionMarker M{};
    M.Position = State.Position;
    const Vec3 Fwd = State.Orientation.Forward();
    M.YawRad = std::atan2(Fwd.Y, Fwd.X);
    M.bValid = true;
    return M;
}

FSimState WarpToSessionMarker(const FSessionMarker& Marker, const FSimConfig& Cfg, float HeightOffsetM) {
    const Vec3 Pos = Marker.Position + Vec3{0.0f, 0.0f, HeightOffsetM};
    const Quat Orient = Quat::FromAxisAngle({0.0f, 0.0f, 1.0f}, Marker.YawRad);
    return BikeSimulator::MakeInitialState(Pos, Orient, Cfg);
}

bool EncodeLineCode(const FSessionMarker& Marker, char OutCode[7], const FLineCodeBounds& Bounds) {
    if (!Marker.bValid || OutCode == nullptr) return false;
    const float SpanX = std::max(1.0f, Bounds.MaxX - Bounds.MinX);
    const float SpanY = std::max(1.0f, Bounds.MaxY - Bounds.MinY);

    const float NormX = Clamp((Marker.Position.X - Bounds.MinX) / SpanX, 0.0f, 1.0f);
    const float NormY = Clamp((Marker.Position.Y - Bounds.MinY) / SpanY, 0.0f, 1.0f);

    float WrappedYaw = std::fmod(Marker.YawRad, kTwoPi);
    if (WrappedYaw < 0.0f) WrappedYaw += kTwoPi;
    const float NormYaw = Clamp(WrappedYaw / kTwoPi, 0.0f, 0.999999f);

    const uint32_t QX = static_cast<uint32_t>(std::lround(NormX * 1023.0f)) & 0x3FFu;
    const uint32_t QY = static_cast<uint32_t>(std::lround(NormY * 1023.0f)) & 0x3FFu;
    const uint32_t QYaw = static_cast<uint32_t>(std::floor(NormYaw * 64.0f)) & 0x3Fu;

    const uint32_t Payload26 = (QX << 16) | (QY << 6) | QYaw;
    const uint32_t Check4 = ComputeLineChecksum4(Payload26);
    const uint32_t Code30 = (Payload26 << 4) | Check4;

    for (int i = 5; i >= 0; --i) {
        const uint32_t Shift = static_cast<uint32_t>((5 - i) * 5);
        OutCode[i] = kBase32Alphabet[(Code30 >> Shift) & 0x1Fu];
    }
    OutCode[6] = '\0';
    return true;
}

bool DecodeLineCode(const char* Code, FSessionMarker& OutMarker, const FLineCodeBounds& Bounds) {
    if (Code == nullptr || std::strlen(Code) != 6) return false;

    uint32_t Code30 = 0;
    for (int i = 0; i < 6; ++i) {
        const int Val = DecodeBase32Char(Code[i]);
        if (Val < 0) return false;
        Code30 = (Code30 << 5) | static_cast<uint32_t>(Val);
    }

    const uint32_t Payload26 = Code30 >> 4;
    const uint32_t Check4 = Code30 & 0xFu;
    if (ComputeLineChecksum4(Payload26) != Check4) {
        return false;
    }

    const uint32_t QX = (Payload26 >> 16) & 0x3FFu;
    const uint32_t QY = (Payload26 >> 6) & 0x3FFu;
    const uint32_t QYaw = Payload26 & 0x3Fu;

    const float SpanX = std::max(1.0f, Bounds.MaxX - Bounds.MinX);
    const float SpanY = std::max(1.0f, Bounds.MaxY - Bounds.MinY);

    OutMarker.Position = {
        Bounds.MinX + (static_cast<float>(QX) / 1023.0f) * SpanX,
        Bounds.MinY + (static_cast<float>(QY) / 1023.0f) * SpanY,
        0.0f
    };
    OutMarker.YawRad = (static_cast<float>(QYaw) / 64.0f) * kTwoPi;
    OutMarker.bValid = true;
    return true;
}

// ===================== Ghost Track =====================

void FGhostTrack::Clear() {
    Samples.clear();
}

void FGhostTrack::RecordSample(float TimeSec, const FSimState& State, float MinIntervalSec) {
    if (!Samples.empty() && (TimeSec - Samples.back().TimeSec) < MinIntervalSec) {
        return;
    }
    FGhostSample S{};
    S.TimeSec = TimeSec;
    S.Position = State.Position;
    S.Orientation = State.Orientation.Normalized();
    S.ActiveTrickId = State.ActiveTrickId;
    S.TrickPhaseQuant = static_cast<uint8_t>(std::lround(Clamp(State.TrickPhase, 0.0f, 1.0f) * 255.0f));
    S.Flags = State.Flags;
    Samples.push_back(S);
}

bool FGhostTrack::SampleAtTime(float TimeSec, FGhostSample& OutSample) const {
    if (Samples.empty()) return false;
    if (TimeSec <= Samples.front().TimeSec) {
        OutSample = Samples.front();
        return true;
    }
    if (TimeSec >= Samples.back().TimeSec) {
        OutSample = Samples.back();
        return true;
    }

    auto It = std::lower_bound(Samples.begin(), Samples.end(), TimeSec,
                               [](const FGhostSample& A, float T) { return A.TimeSec < T; });
    const FGhostSample& B = *It;
    const FGhostSample& A = *(It - 1);
    const float Span = std::max(1e-5f, B.TimeSec - A.TimeSec);
    const float Alpha = Clamp((TimeSec - A.TimeSec) / Span, 0.0f, 1.0f);

    OutSample.TimeSec = TimeSec;
    OutSample.Position = A.Position + (B.Position - A.Position) * Alpha;

    Quat QB = B.Orientation;
    if (QuatDot(A.Orientation, QB) < 0.0f) {
        QB = {-QB.X, -QB.Y, -QB.Z, -QB.W};
    }
    OutSample.Orientation = Quat{
        Lerp(A.Orientation.X, QB.X, Alpha),
        Lerp(A.Orientation.Y, QB.Y, Alpha),
        Lerp(A.Orientation.Z, QB.Z, Alpha),
        Lerp(A.Orientation.W, QB.W, Alpha)
    }.Normalized();
    OutSample.ActiveTrickId = (Alpha < 0.5f) ? A.ActiveTrickId : B.ActiveTrickId;
    OutSample.TrickPhaseQuant = static_cast<uint8_t>(std::lround(
        Lerp(static_cast<float>(A.TrickPhaseQuant), static_cast<float>(B.TrickPhaseQuant), Alpha)));
    OutSample.Flags = (Alpha < 0.5f) ? A.Flags : B.Flags;
    return true;
}

// ===================== Garage Upgrade & Tuning Baker =====================

FBikePhysicsConfig BakeUpgradedBikeConfig(const FBikePhysicsConfig& Base, const FBikeUpgradeLoadout& Loadout) {
    FBikePhysicsConfig Out = Base;

    // 1. Engine / Exhaust / ECU stage (0..3)
    const uint8_t Stage = std::min<uint8_t>(Loadout.EngineStage, 3);
    if (Stage > 0) {
        const float TorqueMult = 1.0f + 0.06f * static_cast<float>(Stage);
        const float RedlineMult = 1.0f + 0.03f * static_cast<float>(Stage);
        for (float& Nm : Out.TorqueCurveNm) {
            Nm *= TorqueMult;
        }
        Out.RedlineRPM *= RedlineMult;
    }

    // 2. Lightweight Titanium Subframe & Swingarm (PHYSICS_SPEC §6: -5 kg, -10% inertia)
    if (Loadout.bTitaniumSubframe) {
        Out.DryMassKg = std::max(70.0f, Out.DryMassKg - 5.0f);
        Out.ChassisInertia *= 0.90f;
    }

    // 3. FMX Seat Cutouts & Flip Levers (+15% trick recovery speed)
    if (Loadout.bFMXSeatCutouts) {
        Out.TrickRecoveryScale *= 1.15f;
    }

    // 4. Freestyle High-Rebound Shock Valving (+12% preload pop efficiency + upper rebound relief)
    if (Loadout.bFreestyleShockValving) {
        Out.PreloadPopBonusScale *= 1.12f;
        Out.RearSusp.FreestyleReboundPopBonus = std::min(0.24f, Out.RearSusp.FreestyleReboundPopBonus + 0.12f);
    }

    // 5. Stunt Rear Hand-Brake + Oversized Front Rotor (+20% brake authority)
    if (Loadout.bStuntHandBrakeKit) {
        Out.FrontBrakeMaxNm *= 1.20f;
        Out.RearBrakeMaxNm *= 1.20f;
    }

    // 6. Sprocket gearing & 20-click suspension clickers
    const float FrontT = Clamp(static_cast<float>(Loadout.FrontSprocketTeeth), 11.0f, 16.0f);
    const float RearT = Clamp(static_cast<float>(Loadout.RearSprocketTeeth), 42.0f, 56.0f);
    Out.FinalDriveRatio = RearT / FrontT;

    Out.FrontSusp.CompClicks = static_cast<int8_t>(std::clamp<int>(Loadout.FrontCompClicks, 0, 20));
    Out.FrontSusp.ReboundClicks = static_cast<int8_t>(std::clamp<int>(Loadout.FrontReboundClicks, 0, 20));
    Out.RearSusp.CompClicks = static_cast<int8_t>(std::clamp<int>(Loadout.RearCompClicks, 0, 20));
    Out.RearSusp.ReboundClicks = static_cast<int8_t>(std::clamp<int>(Loadout.RearReboundClicks, 0, 20));

    return Out;
}

} // namespace mm::sim
