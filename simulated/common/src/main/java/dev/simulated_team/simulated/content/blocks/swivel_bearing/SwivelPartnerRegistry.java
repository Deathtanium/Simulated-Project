package dev.simulated_team.simulated.content.blocks.swivel_bearing;

import dev.ryanhcode.sable.api.math.OrientedBoundingBox3d;
import dev.ryanhcode.sable.api.physics.mass.MassData;
import dev.ryanhcode.sable.api.sublevel.SubLevelContainer;
import dev.ryanhcode.sable.sublevel.ServerSubLevel;
import net.minecraft.server.level.ServerLevel;
import org.jetbrains.annotations.Nullable;
import org.joml.Vector3d;
import org.joml.Vector3dc;

import java.util.UUID;
import java.util.concurrent.ConcurrentHashMap;

/**
 * Tracks which {@link ServerSubLevel} hosts the chassis side of a swivel bearing vs the steered
 * assembly. Used so physics code on the steered plot (e.g. wheel mounts) can account for the
 * partnered body's mass when scaling forces.
 */
public final class SwivelPartnerRegistry {

    private static final ConcurrentHashMap<UUID, UUID> CHASSIS_BY_STEER_ASSEMBLY = new ConcurrentHashMap<>();

    private SwivelPartnerRegistry() {
    }

    /**
     * Call when a rotary constraint is created between the chassis sub-level and the steered assembly.
     */
    public static void register(final ServerSubLevel chassisSubLevel, final ServerSubLevel steerAssemblySubLevel) {
        CHASSIS_BY_STEER_ASSEMBLY.put(steerAssemblySubLevel.getUniqueId(), chassisSubLevel.getUniqueId());
    }

    /**
     * Call when the swivel is disassembled or its constraint is removed.
     */
    public static void unregisterSteerAssembly(final UUID steerAssemblyUniqueId) {
        CHASSIS_BY_STEER_ASSEMBLY.remove(steerAssemblyUniqueId);
    }

    /**
     * @return the chassis sub-level UUID partnered with this steered assembly, if any
     */
    public static @Nullable UUID getChassisUniqueId(final UUID steerAssemblyUniqueId) {
        return CHASSIS_BY_STEER_ASSEMBLY.get(steerAssemblyUniqueId);
    }

    /**
     * Resolves the chassis {@link ServerSubLevel} for a wheel mount (or other block) that lives on
     * the steered swivel assembly.
     */
    public static @Nullable ServerSubLevel resolveChassisPartner(final ServerLevel level, final ServerSubLevel steerAssemblySubLevel) {
        final UUID chassisId = CHASSIS_BY_STEER_ASSEMBLY.get(steerAssemblySubLevel.getUniqueId());
        if (chassisId == null) {
            return null;
        }
        final SubLevelContainer container = SubLevelContainer.getContainer(level);
        if (container == null) {
            return null;
        }
        final var subLevel = container.getSubLevel(chassisId);
        return subLevel instanceof final ServerSubLevel serverSubLevel ? serverSubLevel : null;
    }

    /**
     * Combines inverse normal mass for suspension along the steered assembly's local +Y axis with the
     * chassis body's contribution at the same world-space contact, matching the parallel-axis style
     * combination used elsewhere (e.g. Launched Plunger).
     */
    public static double combinedInverseNormalMassForSuspension(
            final ServerSubLevel steerAssemblySubLevel,
            final Vector3dc wheelContactLocalPos,
            final MassData steerMassData,
            final @Nullable ServerSubLevel chassisPartner
    ) {
        double inverseNormalMass = steerMassData.getInverseNormalMass(wheelContactLocalPos, OrientedBoundingBox3d.UP);

        if (chassisPartner == null || chassisPartner == steerAssemblySubLevel) {
            return inverseNormalMass;
        }

        final Vector3d worldContact = steerAssemblySubLevel.logicalPose().transformPosition(wheelContactLocalPos, new Vector3d());
        final Vector3d chassisContact = chassisPartner.logicalPose().transformPositionInverse(worldContact, new Vector3d());

        final Vector3d worldAxis = steerAssemblySubLevel.logicalPose().transformNormal(OrientedBoundingBox3d.UP, new Vector3d());
        final Vector3d chassisAxis = chassisPartner.logicalPose().transformNormalInverse(worldAxis, new Vector3d());

        inverseNormalMass = Math.max(inverseNormalMass, chassisPartner.getMassTracker().getInverseNormalMass(chassisContact, chassisAxis));
        return inverseNormalMass;
    }
}
