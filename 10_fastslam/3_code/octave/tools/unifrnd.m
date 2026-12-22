% Random number between a and b. Octave 8 has no unifrnd of its own
function r = unifrnd(a, b)
  r = a + (b - a) * rand();
end
