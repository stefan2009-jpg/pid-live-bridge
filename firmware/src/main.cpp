float iLimit = 1.0f / max(ki, 1e-6f);
integral = constrain(integral + err * dt, -iLimit, iLimit);
