#include "offset_probe.h"

#include <cassert>
#include <cstdio>

using namespace bambu6dof;

int main() {
  // 1. QtGlRenderer Viewer vtable slot 0: sub rcx, 0xa8; jmp ...
  {
    const uint8_t code[] = {0x48, 0x81, 0xE9, 0xA8, 0x00, 0x00, 0x00, 0xE9,
                            0x54, 0xFF, 0xFF, 0xFF};
    size_t off = 0;
    assert(ProbeSubRcxImm(code, sizeof(code), 0x10, 0x400, off));
    assert(off == 0xA8);
  }
  // Short imm8 form: sub rcx, 0x60
  {
    const uint8_t code[] = {0x48, 0x83, 0xE9, 0x60, 0xE9, 0x00, 0x00, 0x00, 0x00};
    size_t off = 0;
    assert(ProbeSubRcxImm(code, sizeof(code), 0x10, 0x400, off));
    assert(off == 0x60);
  }

  // 2. OrthographicCamera::SetTranslate: sub rsp, 0x28; cmp byte [rcx+0x388], 0
  {
    const uint8_t code[] = {0x48, 0x83, 0xEC, 0x28, 0x80, 0xB9, 0x88,
                            0x03, 0x00, 0x00, 0x00, 0x75, 0x2D};
    size_t off = 0;
    assert(ProbeCmpByteRcxZero(code, sizeof(code), 0x40, 0x800, off));
    assert(off == 0x388);
  }

  // 3. OrthographicCamera::GetTranslate (disp8 0x30) & PerspectiveCamera::GetRotate (disp32 0x98)
  {
    const uint8_t code[] = {0x0F, 0x10, 0x41, 0x30, 0x48, 0x8B, 0xC2, 0xC3};
    size_t off = 0;
    assert(ProbeMovupsXmm0Rcx(code, sizeof(code), 0x08, 0x400, off));
    assert(off == 0x30);
  }
  {
    const uint8_t code[] = {0x0F, 0x10, 0x81, 0x98, 0x00, 0x00, 0x00, 0xC3};
    size_t off = 0;
    assert(ProbeMovupsXmm0Rcx(code, sizeof(code), 0x08, 0x400, off));
    assert(off == 0x98);
  }

  // 4. OrthographicCamera::GetMatrix: movsd xmm1, [rbx+0x18]
  {
    const uint8_t code[] = {0x90, 0x90, 0xF2, 0x0F, 0x10, 0x4B, 0x18, 0x48,
                            0x8D, 0x4D, 0xA0};
    size_t off = 0;
    assert(ProbeMovsdFromReg(code, sizeof(code), 0x08, 0x200, off));
    assert(off == 0x18);
  }

  // 5. Viewer::GetCamera (0x1E8) & Viewer::GetSceneData (0x188)
  {
    const uint8_t code[] = {
        0x48, 0x8B, 0x86, 0xF0, 0x01, 0x00, 0x00,  // mov rax, [rsi+0x1f0]
        0x48, 0x85, 0xC0,                          // test rax, rax
        0x74, 0x04,                                // je +4
        0xF0, 0xFF, 0x40, 0x08,                    // lock inc [rax+8]
        0x48, 0x8B, 0x86, 0xE8, 0x01, 0x00, 0x00,  // mov rax, [rsi+0x1e8]
        0x48, 0x8D, 0x8E, 0xF8, 0x01, 0x00, 0x00,  // lea rcx, [rsi+0x1f8]
        0x48, 0x89, 0x03,                          // mov [rbx], rax
    };
    size_t off = 0;
    assert(ProbeSharedPtrGetterOffset(code, sizeof(code), 0x40, 0x800, off));
    assert(off == 0x1E8);
  }

  std::printf("test_offset_probe: all tests passed\n");
  return 0;
}
