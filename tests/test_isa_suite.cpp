// Feature regression suite: standalone ISA (isa_suppression_pure.h).
#define main isa_standalone_main
#include "test_v326_isa_standalone_pure.cpp"
#undef main
#define main isa_independent_main
#include "test_v327_isa_independent_pure.cpp"
#undef main
int main() {
  if (isa_standalone_main()) return 1;
  if (isa_independent_main()) return 1;
  return 0;
}
