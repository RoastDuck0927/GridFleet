/** Display interpolation only; business state remains on the simulation server. */
export function trajectoryPosition(trajectory, time) {
  let last = trajectory.initial;
  for (const segment of trajectory.segments) {
    if (time < segment.start_time) return last;
    const p = segment.profile;
    const duration = p.acceleration_time + p.cruise_time + p.deceleration_time;
    if (time <= segment.start_time + duration) {
      const t = time - segment.start_time;
      let distance;
      if (t <= 0) distance = 0;
      else if (t >= duration) distance = p.distance;
      else if (t < p.acceleration_time) distance = .5 * p.acceleration * t * t;
      else if (t < p.acceleration_time + p.cruise_time)
        distance = .5 * p.acceleration * p.acceleration_time ** 2 + p.peak_speed * (t - p.acceleration_time);
      else distance = p.distance - .5 * p.deceleration * (duration - t) ** 2;
      const ratio = p.distance === 0 ? 0 : distance / p.distance;
      return [segment.start[0] + (segment.end[0] - segment.start[0]) * ratio,
              segment.start[1] + (segment.end[1] - segment.start[1]) * ratio];
    }
    last = segment.end;
  }
  return last;
}
