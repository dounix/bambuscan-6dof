#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace bambu6dof {

// Pure x86-64 machine-code offset probers for self-healing struct layouts.
// Each prober scans a bounded window of code bytes, validates the extracted
// displacement against [minOff, maxOff], and returns true on a clean match.

inline int32_t ReadI32LE(const uint8_t* p) {
  int32_t v = 0;
  std::memcpy(&v, p, sizeof(v));
  return v;
}

// Probes MSVC multiple-inheritance this-adjustor thunk at vtable slot 0:
//   48 81 E9 <imm32>   sub rcx, imm32
//   48 83 E9 <imm8>    sub rcx, imm8
inline bool ProbeSubRcxImm(const uint8_t* code, size_t len, size_t minOff,
                           size_t maxOff, size_t& outOff) {
  if (!code || len < 4) return false;
  for (size_t i = 0; i + 4 <= len && i < 16; ++i) {
    if (i + 7 <= len && code[i] == 0x48 && code[i + 1] == 0x81 &&
        code[i + 2] == 0xE9) {
      const int32_t imm = ReadI32LE(code + i + 3);
      if (imm > 0 && static_cast<size_t>(imm) >= minOff &&
          static_cast<size_t>(imm) <= maxOff) {
        outOff = static_cast<size_t>(imm);
        return true;
      }
    }
    if (code[i] == 0x48 && code[i + 1] == 0x83 && code[i + 2] == 0xE9) {
      const uint8_t imm = code[i + 3];
      if (imm >= minOff && imm <= maxOff) {
        outOff = imm;
        return true;
      }
    }
  }
  return false;
}

// Probes `cmp byte ptr [rcx + disp], 0`:
//   80 B9 <disp32> 00   cmp byte ptr [rcx + disp32], 0
//   80 79 <disp8>  00   cmp byte ptr [rcx + disp8], 0
inline bool ProbeCmpByteRcxZero(const uint8_t* code, size_t len, size_t minOff,
                                size_t maxOff, size_t& outOff) {
  if (!code || len < 4) return false;
  for (size_t i = 0; i + 4 <= len; ++i) {
    if (i + 7 <= len && code[i] == 0x80 && code[i + 1] == 0xB9 &&
        code[i + 6] == 0x00) {
      const int32_t disp = ReadI32LE(code + i + 2);
      if (disp > 0 && static_cast<size_t>(disp) >= minOff &&
          static_cast<size_t>(disp) <= maxOff) {
        outOff = static_cast<size_t>(disp);
        return true;
      }
    }
    if (code[i] == 0x80 && code[i + 1] == 0x79 && code[i + 3] == 0x00) {
      const int8_t disp = static_cast<int8_t>(code[i + 2]);
      if (disp > 0 && static_cast<size_t>(disp) >= minOff &&
          static_cast<size_t>(disp) <= maxOff) {
        outOff = static_cast<size_t>(disp);
        return true;
      }
    }
  }
  return false;
}

// Probes `movups xmm0, [rcx + disp]` at the start of a simple getter
// (e.g., OrthographicCamera::GetTranslate / GetRotate):
//   0F 10 41 <disp8>    movups xmm0, [rcx + disp8]
//   0F 10 81 <disp32>   movups xmm0, [rcx + disp32]
inline bool ProbeMovupsXmm0Rcx(const uint8_t* code, size_t len, size_t minOff,
                               size_t maxOff, size_t& outOff) {
  if (!code || len < 4) return false;
  for (size_t i = 0; i + 4 <= len && i < 32; ++i) {
    if (code[i] == 0x0F && code[i + 1] == 0x10 && code[i + 2] == 0x41) {
      const int8_t disp = static_cast<int8_t>(code[i + 3]);
      if (disp > 0 && static_cast<size_t>(disp) >= minOff &&
          static_cast<size_t>(disp) <= maxOff) {
        outOff = static_cast<size_t>(disp);
        return true;
      }
    }
    if (i + 7 <= len && code[i] == 0x0F && code[i + 1] == 0x10 &&
        code[i + 2] == 0x81) {
      const int32_t disp = ReadI32LE(code + i + 3);
      if (disp > 0 && static_cast<size_t>(disp) >= minOff &&
          static_cast<size_t>(disp) <= maxOff) {
        outOff = static_cast<size_t>(disp);
        return true;
      }
    }
  }
  return false;
}

// Probes `movsd xmmN, [reg + disp]` (e.g., OrthographicCamera::GetMatrix
// loading scale from [rbx + 0x18] into xmm1):
//   F2 0F 10 [40..7F] <disp8>   (excluding rsp=4 / rbp=5 base where SIB/rbp)
//   F2 0F 10 [80..BF] <disp32>
inline bool ProbeMovsdFromReg(const uint8_t* code, size_t len, size_t minOff,
                              size_t maxOff, size_t& outOff) {
  if (!code || len < 5) return false;
  for (size_t i = 0; i + 5 <= len; ++i) {
    if (code[i] != 0xF2 || code[i + 1] != 0x0F || code[i + 2] != 0x10) {
      continue;
    }
    const uint8_t modrm = code[i + 3];
    const uint8_t mod = (modrm >> 6) & 0x3;
    const uint8_t rm = modrm & 0x7;
    if (rm == 4 || rm == 5) {
      continue;  // skip [rsp+...] stack loads and [rbp+...] frame loads
    }
    if (mod == 1) {
      const int8_t disp = static_cast<int8_t>(code[i + 4]);
      if (disp > 0 && static_cast<size_t>(disp) >= minOff &&
          static_cast<size_t>(disp) <= maxOff) {
        outOff = static_cast<size_t>(disp);
        return true;
      }
    } else if (mod == 2 && i + 8 <= len) {
      const int32_t disp = ReadI32LE(code + i + 4);
      if (disp > 0 && static_cast<size_t>(disp) >= minOff &&
          static_cast<size_t>(disp) <= maxOff) {
        outOff = static_cast<size_t>(disp);
        return true;
      }
    }
  }
  return false;
}

// Probes MSVC `SharedPtr<T> Viewer::GetCamera() / GetSceneData()` body:
//   48 8B 86 <disp32>   mov rax, [rsi + disp32]
//   ... (within 16 bytes) ...
//   48 89 03            mov [rbx], rax
// Also supports rdi/rbx/rcx as base reg and rdx/rdi/rsi as out reg.
inline bool ProbeSharedPtrGetterOffset(const uint8_t* code, size_t len,
                                       size_t minOff, size_t maxOff,
                                       size_t& outOff) {
  if (!code || len < 12) return false;
  for (size_t i = 0; i + 7 <= len; ++i) {
    if (code[i] != 0x48 || code[i + 1] != 0x8B) {
      continue;
    }
    const uint8_t modrm = code[i + 2];
    const uint8_t mod = (modrm >> 6) & 0x3;
    const uint8_t reg = (modrm >> 3) & 0x7;
    const uint8_t rm = modrm & 0x7;
    if (mod != 2 || reg != 0 || rm == 4 || rm == 5) {
      continue;  // require `mov rax, [non-stack-reg + disp32]`
    }
    const int32_t disp = ReadI32LE(code + i + 3);
    if (disp <= 0 || static_cast<size_t>(disp) < minOff ||
        static_cast<size_t>(disp) > maxOff) {
      continue;
    }
    // Confirm `mov [out_reg], rax` (`48 89 03`, `48 89 02`, `48 89 07`, or `48 89 06`)
    // appears within the next 16 bytes.
    const size_t searchEnd = (i + 23 < len) ? (i + 23) : len;
    for (size_t j = i + 7; j + 3 <= searchEnd; ++j) {
      if (code[j] == 0x48 && code[j + 1] == 0x89 &&
          (code[j + 2] == 0x03 || code[j + 2] == 0x02 ||
           code[j + 2] == 0x07 || code[j + 2] == 0x06)) {
        outOff = static_cast<size_t>(disp);
        return true;
      }
    }
  }
  return false;
}

}  // namespace bambu6dof
