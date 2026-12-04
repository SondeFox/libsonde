// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Clive Blackledge
#include "types.h"

namespace sonde {

const char* typeName(Type t) {
    switch (t) {
        case Type::RS41:    return "Vaisala RS41";
        case Type::RS92:    return "Vaisala RS92";
        case Type::DFM:     return "Graw DFM";
        case Type::DFM06:   return "Graw DFM06";
        case Type::DFM09:   return "Graw DFM09";
        case Type::DFM17:   return "Graw DFM17";
        case Type::M10:     return "Meteomodem M10";
        case Type::M20:     return "Meteomodem M20";
        case Type::iMet4:   return "Intermet iMet-4";
        case Type::iMet54:  return "Intermet iMet-54";
        case Type::LMS6:    return "Lockheed LMS6";
        case Type::Meisei:  return "Meisei";
        case Type::MRZ:     return "Meteo-Radiy MRZ";
        case Type::MTS01:   return "Meteosis MTS01";
        case Type::iMet:    return "Intermet iMet (model pending)";
        case Type::iMet1:   return "Intermet iMet-1-RS";
        case Type::C50:     return "Meteolabor SRS-C50";
        case Type::HorusV1: return "Horus Binary V1";
        case Type::HorusV2: return "Horus Binary V2";
        case Type::HorusV3: return "Horus Binary V3";
        case Type::OpenStratoKit: return "openSTRATOkit RTTY";
        case Type::Unknown: return "Unknown";
    }
    return "Unknown";
}

const char* typeShortName(Type t) {
    switch (t) {
        case Type::RS41:    return "RS41";
        case Type::RS92:    return "RS92";
        case Type::DFM:     return "DFM";
        case Type::DFM06:   return "DFM06";
        case Type::DFM09:   return "DFM09";
        case Type::DFM17:   return "DFM17";
        case Type::M10:     return "M10";
        case Type::M20:     return "M20";
        case Type::iMet4:   return "iMet-4";
        case Type::iMet54:  return "iMet-54";
        case Type::LMS6:    return "LMS6";
        case Type::Meisei:  return "Meisei";
        case Type::MRZ:     return "MRZ";
        case Type::MTS01:   return "MTS01";
        case Type::iMet:    return "iMet";
        case Type::iMet1:   return "iMet-1";
        case Type::C50:     return "C50";
        case Type::HorusV1: return "HorusV1";
        case Type::HorusV2: return "HorusV2";
        case Type::HorusV3: return "HorusV3";
        case Type::OpenStratoKit: return "openSTRATOkit";
        case Type::Unknown: return "Unknown";
    }
    return "Unknown";
}

} // namespace sonde
