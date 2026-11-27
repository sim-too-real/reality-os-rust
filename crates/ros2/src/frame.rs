//! Rigid-frame vector rotation for recorded transforms.
//!
//! A quaternion that is not a unit quaternion does not rotate a vector.
//! The caller keeps that sample inconclusive.

const UNIT_TOLERANCE: f64 = 1.0e-3;

/// Rotate `vector` by a quaternion stored as `[x, y, z, w]`.
pub fn rotate_vector(quaternion_xyzw: [f64; 4], vector: [f64; 3]) -> Option<[f64; 3]> {
    let [x, y, z, w] = quaternion_xyzw;
    let norm_sq = x * x + y * y + z * z + w * w;
    if !norm_sq.is_finite() || !vector.iter().all(|component| component.is_finite()) {
        return None;
    }
    let norm = norm_sq.sqrt();
    if (norm - 1.0).abs() > UNIT_TOLERANCE {
        return None;
    }
    let scale = norm.recip();
    let (x, y, z, w) = (x * scale, y * scale, z * scale, w * scale);
    let tx = 2.0 * (y * vector[2] - z * vector[1]);
    let ty = 2.0 * (z * vector[0] - x * vector[2]);
    let tz = 2.0 * (x * vector[1] - y * vector[0]);
    Some([
        vector[0] + w * tx + (y * tz - z * ty),
        vector[1] + w * ty + (z * tx - x * tz),
        vector[2] + w * tz + (x * ty - y * tx),
    ])
}

pub fn conjugate(quaternion_xyzw: [f64; 4]) -> [f64; 4] {
    [
        -quaternion_xyzw[0],
        -quaternion_xyzw[1],
        -quaternion_xyzw[2],
        quaternion_xyzw[3],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_quaternion_leaves_a_vector_unchanged() {
        let rotated = rotate_vector([0.0, 0.0, 0.0, 1.0], [0.2, -0.4, 0.6]).unwrap();
        for (got, want) in rotated.iter().zip([0.2, -0.4, 0.6]) {
            assert!((got - want).abs() < 1e-12);
        }
    }

    #[test]
    fn quarter_turn_about_z_maps_x_to_y() {
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let rotated = rotate_vector([0.0, 0.0, half, half], [1.0, 0.0, 0.0]).unwrap();
        assert!(rotated[0].abs() < 1e-12);
        assert!((rotated[1] - 1.0).abs() < 1e-12);
        assert!(rotated[2].abs() < 1e-12);
    }

    #[test]
    fn non_unit_quaternion_is_not_a_rotation() {
        assert!(rotate_vector([1.0, 0.0, 0.0, 1.0], [1.0, 0.0, 0.0]).is_none());
    }
}
