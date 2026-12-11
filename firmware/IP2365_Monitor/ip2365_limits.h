#pragma once

// Kept in a header so the Arduino sketch preprocessor can see this type
// before it inserts function prototypes.
struct Limits {
  int batMa;
  int vinMa;
  bool batInf;
  bool vinInf;
  bool batMissing;
  bool vinMissing;
  int actualBatMa;
};
