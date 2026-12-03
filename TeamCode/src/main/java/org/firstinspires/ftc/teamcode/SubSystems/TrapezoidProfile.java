package org.firstinspires.ftc.teamcode.SubSystems;

public class TrapezoidProfile {

    public static class Constraints {
        public final double maxVelocity;
        public final double maxAcceleration;

        public Constraints(double maxVelocity, double maxAcceleration) {
            this.maxVelocity = maxVelocity;
            this.maxAcceleration = maxAcceleration;
        }
    }

    public static class State {
        public double position;
        public double velocity;

        public State() {
            this.position = 0.0;
            this.velocity = 0.0;
        }

        public State(double position, double velocity) {
            this.position = position;
            this.velocity = velocity;
        }
    }

    private final Constraints constraints;

    public TrapezoidProfile(Constraints constraints) {
        this.constraints = constraints;
    }

    public State calculate(double dt, State current, State goal) {
        double distanceToGo = goal.position - current.position;
        double direction = Math.signum(distanceToGo);
        double remainingDistance = Math.abs(distanceToGo);

        double decelVelocity = Math.sqrt(2.0 * constraints.maxAcceleration * remainingDistance);

        double targetVelocity = Math.min(constraints.maxVelocity, decelVelocity) * direction;

        if (remainingDistance < 0.001 && Math.abs(current.velocity) < 0.01) {
            return new State(goal.position, 0.0);
        }

        double velocityDifference = targetVelocity - current.velocity;
        double maxVelocityChange = constraints.maxAcceleration * dt;
        double appliedVelocityChange = Math.max(-maxVelocityChange, Math.min(maxVelocityChange, velocityDifference));
        
        double nextVelocity = current.velocity + appliedVelocityChange;
        double nextPosition = current.position + nextVelocity * dt;

        if ((direction > 0 && nextPosition > goal.position) || (direction < 0 && nextPosition < goal.position)) {
            nextPosition = goal.position;
            nextVelocity = 0.0;
        }

        return new State(nextPosition, nextVelocity);
    }
}