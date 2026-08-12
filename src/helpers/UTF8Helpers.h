#pragma once

#include <stddef.h>
#include <stdint.h>

namespace mesh {

inline bool isUtf8Continuation(uint8_t byte) {
  return (byte & 0xC0) == 0x80;
}

inline bool decodeUtf8CodePoint(const char* text, uint32_t& code_point, size_t& sequence_length) {
  if (text == nullptr || text[0] == '\0') return false;

  const uint8_t first = static_cast<uint8_t>(text[0]);
  if (first <= 0x7F) {
    code_point = first;
    sequence_length = 1;
    return true;
  }

  if (first >= 0xC2 && first <= 0xDF) {
    sequence_length = 2;
    code_point = first & 0x1F;
  } else if (first >= 0xE0 && first <= 0xEF) {
    sequence_length = 3;
    code_point = first & 0x0F;
  } else if (first >= 0xF0 && first <= 0xF4) {
    sequence_length = 4;
    code_point = first & 0x07;
  } else {
    sequence_length = 1;
    return false;
  }

  for (size_t i = 1; i < sequence_length; i++) {
    if (text[i] == '\0') {
      sequence_length = 1;
      return false;
    }

    const uint8_t continuation = static_cast<uint8_t>(text[i]);
    if (!isUtf8Continuation(continuation)) {
      sequence_length = 1;
      return false;
    }
    code_point = (code_point << 6) | (continuation & 0x3F);
  }

  if ((sequence_length == 3 && code_point < 0x800)
      || (sequence_length == 3 && code_point >= 0xD800 && code_point <= 0xDFFF)
      || (sequence_length == 4 && (code_point < 0x10000 || code_point > 0x10FFFF))) {
    sequence_length = 1;
    return false;
  }

  return true;
}

inline char latinDiacriticToAscii(uint32_t code_point) {
  switch (code_point) {
    case 0x00C0: case 0x00C1: case 0x00C2: case 0x00C3: case 0x00C4: case 0x00C5:
    case 0x0100: case 0x0102: case 0x0104:
      return 'A';
    case 0x00E0: case 0x00E1: case 0x00E2: case 0x00E3: case 0x00E4: case 0x00E5:
    case 0x0101: case 0x0103: case 0x0105:
      return 'a';
    case 0x00C7: case 0x0106: case 0x0108: case 0x010A: case 0x010C:
      return 'C';
    case 0x00E7: case 0x0107: case 0x0109: case 0x010B: case 0x010D:
      return 'c';
    case 0x010E: case 0x0110:
      return 'D';
    case 0x010F: case 0x0111:
      return 'd';
    case 0x00C8: case 0x00C9: case 0x00CA: case 0x00CB:
    case 0x0112: case 0x0114: case 0x0116: case 0x0118: case 0x011A:
      return 'E';
    case 0x00E8: case 0x00E9: case 0x00EA: case 0x00EB:
    case 0x0113: case 0x0115: case 0x0117: case 0x0119: case 0x011B:
      return 'e';
    case 0x011C: case 0x011E: case 0x0120: case 0x0122:
      return 'G';
    case 0x011D: case 0x011F: case 0x0121: case 0x0123:
      return 'g';
    case 0x0124: case 0x0126:
      return 'H';
    case 0x0125: case 0x0127:
      return 'h';
    case 0x00CC: case 0x00CD: case 0x00CE: case 0x00CF:
    case 0x0128: case 0x012A: case 0x012C: case 0x012E: case 0x0130:
      return 'I';
    case 0x00EC: case 0x00ED: case 0x00EE: case 0x00EF:
    case 0x0129: case 0x012B: case 0x012D: case 0x012F: case 0x0131:
      return 'i';
    case 0x0134:
      return 'J';
    case 0x0135:
      return 'j';
    case 0x0136:
      return 'K';
    case 0x0137:
      return 'k';
    case 0x0139: case 0x013B: case 0x013D: case 0x013F: case 0x0141:
      return 'L';
    case 0x013A: case 0x013C: case 0x013E: case 0x0140: case 0x0142:
      return 'l';
    case 0x00D1: case 0x0143: case 0x0145: case 0x0147:
      return 'N';
    case 0x00F1: case 0x0144: case 0x0146: case 0x0148: case 0x0149:
      return 'n';
    case 0x00D2: case 0x00D3: case 0x00D4: case 0x00D5: case 0x00D6: case 0x00D8:
    case 0x014C: case 0x014E: case 0x0150: case 0x0152:
      return 'O';
    case 0x00F2: case 0x00F3: case 0x00F4: case 0x00F5: case 0x00F6: case 0x00F8:
    case 0x014D: case 0x014F: case 0x0151: case 0x0153:
      return 'o';
    case 0x0154: case 0x0156: case 0x0158:
      return 'R';
    case 0x0155: case 0x0157: case 0x0159:
      return 'r';
    case 0x015A: case 0x015C: case 0x015E: case 0x0160:
      return 'S';
    case 0x015B: case 0x015D: case 0x015F: case 0x0161: case 0x017F:
      return 's';
    case 0x0162: case 0x0164: case 0x0166:
      return 'T';
    case 0x0163: case 0x0165: case 0x0167:
      return 't';
    case 0x00D9: case 0x00DA: case 0x00DB: case 0x00DC:
    case 0x0168: case 0x016A: case 0x016C: case 0x016E: case 0x0170: case 0x0172:
      return 'U';
    case 0x00F9: case 0x00FA: case 0x00FB: case 0x00FC:
    case 0x0169: case 0x016B: case 0x016D: case 0x016F: case 0x0171: case 0x0173:
      return 'u';
    case 0x0174:
      return 'W';
    case 0x0175:
      return 'w';
    case 0x00DD: case 0x0176: case 0x0178:
      return 'Y';
    case 0x00FD: case 0x00FF: case 0x0177:
      return 'y';
    case 0x0179: case 0x017B: case 0x017D:
      return 'Z';
    case 0x017A: case 0x017C: case 0x017E:
      return 'z';
    default:
      return 0;
  }
}

inline bool isCombiningDiacritic(uint32_t code_point) {
  return (code_point >= 0x0300 && code_point <= 0x036F)
      || (code_point >= 0x1AB0 && code_point <= 0x1AFF)
      || (code_point >= 0x1DC0 && code_point <= 0x1DFF)
      || (code_point >= 0xFE20 && code_point <= 0xFE2F);
}

// Produces text that the byte-oriented display fonts can render. Common Latin
// diacritics are reduced to their base letter; other Unicode characters use a
// CP437 full block as a visible fallback.
inline size_t transliterateUtf8ForDisplay(char* dest, const char* src, size_t dest_size) {
  if (dest == nullptr || dest_size == 0) return 0;

  size_t output_length = 0;
  if (src == nullptr) {
    dest[0] = '\0';
    return output_length;
  }

  for (size_t offset = 0; src[offset] != '\0' && output_length + 1 < dest_size;) {
    uint32_t code_point = 0;
    size_t sequence_length = 1;
    const bool valid = decodeUtf8CodePoint(src + offset, code_point, sequence_length);

    if (!valid) {
      dest[output_length++] = static_cast<char>(0xDB);
      offset++;
      continue;
    }

    offset += sequence_length;
    if (code_point >= 32 && code_point <= 126) {
      dest[output_length++] = static_cast<char>(code_point);
      continue;
    }

    const char ascii = latinDiacriticToAscii(code_point);
    if (ascii != 0) {
      dest[output_length++] = ascii;
    } else if (!isCombiningDiacritic(code_point)) {
      dest[output_length++] = static_cast<char>(0xDB);
    }
  }

  dest[output_length] = '\0';
  return output_length;
}

inline size_t validUtf8PrefixLength(const char* text, size_t max_bytes) {
  if (text == nullptr) return 0;

  size_t offset = 0;
  while (text[offset] != '\0') {
    const uint8_t first = static_cast<uint8_t>(text[offset]);
    size_t sequence_length = 0;

    if (first <= 0x7F) {
      sequence_length = 1;
    } else if (first >= 0xC2 && first <= 0xDF) {
      sequence_length = 2;
    } else if (first >= 0xE0 && first <= 0xEF) {
      sequence_length = 3;
    } else if (first >= 0xF0 && first <= 0xF4) {
      sequence_length = 4;
    } else {
      break;
    }

    if (offset + sequence_length > max_bytes) break;

    bool complete = true;
    for (size_t i = 1; i < sequence_length; i++) {
      if (text[offset + i] == '\0' || !isUtf8Continuation(static_cast<uint8_t>(text[offset + i]))) {
        complete = false;
        break;
      }
    }
    if (!complete) break;

    if (sequence_length == 3) {
      const uint8_t second = static_cast<uint8_t>(text[offset + 1]);
      if ((first == 0xE0 && second < 0xA0) || (first == 0xED && second > 0x9F)) break;
    } else if (sequence_length == 4) {
      const uint8_t second = static_cast<uint8_t>(text[offset + 1]);
      if ((first == 0xF0 && second < 0x90) || (first == 0xF4 && second > 0x8F)) break;
    }

    offset += sequence_length;
  }
  return offset;
}

}  // namespace mesh
