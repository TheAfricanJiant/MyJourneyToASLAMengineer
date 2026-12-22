% Random number from a Gaussian. Octave 8 has no normrnd of its own
function r = normrnd(mu, sigma)
  r = mu + sigma .* randn(size(mu));
end
