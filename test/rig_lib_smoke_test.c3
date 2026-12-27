<*
 Smoke test verifying `kiln` builds and runs against shared `rig.c3l` and `collision.c3l`.
*>
module kiln::rig_smoke_test;

import collision;
import gltf;
import kiln::kmath;
import rig;
import std::collections::list;
import std::core::test;
import std::math;
import std::math::matrix;
import std::math::vector;

fn void append_box(List {Vec3f}* pos, List {uint}* idx, Vec3f lo, Vec3f hi)
{
	uint base = (uint)pos.len();
	pos.push({ lo.x, lo.y, lo.z });
	pos.push({ hi.x, lo.y, lo.z });
	pos.push({ hi.x, hi.y, lo.z });
	pos.push({ lo.x, hi.y, lo.z });
	pos.push({ lo.x, lo.y, hi.z });
	pos.push({ hi.x, lo.y, hi.z });
	pos.push({ hi.x, hi.y, hi.z });
	pos.push({ lo.x, hi.y, hi.z });

	uint[36] tris = {
		0, 2, 1, 0, 3, 2,
		4, 5, 6, 4, 6, 7,
		0, 1, 5, 0, 5, 4,
		3, 6, 2, 3, 7, 6,
		0, 4, 7, 0, 7, 3,
		1, 2, 6, 1, 6, 5,
	};
	foreach (i : tris) idx.push(base + i);
}

fn void test_rig_library_end_to_end() @test
{
	List {Vec3f} pos;
	List {uint} idx;
	pos.init(mem);
	idx.init(mem);
	defer { pos.free(); idx.free(); }

	append_box(&pos, &idx, { -0.35f, 0.0f, -0.15f }, { -0.05f, 0.8f, 0.15f });
	append_box(&pos, &idx, { 0.05f, 0.0f, -0.15f }, { 0.35f, 0.8f, 0.15f });

	rig::TriMesh mesh = { .positions = pos.array_view(), .indices = idx.array_view() };
	rig::MeshShells shells = rig::build_shells(mem, mesh);
	defer shells.free(mem);
	test::@check(shells.count == 2);

	rig::MeshVoxels voxels = rig::build_voxels(mem, mesh, 24, null, &shells);
	defer voxels.free(mem);
	test::@check(voxels.usable());

	Vec3f[3] joints = { { 0.0f, 0.85f, 0.0f }, { -0.2f, 0.6f, 0.0f }, { 0.2f, 0.6f, 0.0f } };
	int[3] parents = { -1, 0, 0 };
	rig::Skeleton skel = { .joints = joints[..], .parents = parents[..] };

	float[] dense = rig::bind_geodesic(mem, &voxels, mesh.positions, skel.joints, skel.parents, &shells);
	defer mem::free(dense);
	test::@check(dense.len == mesh.positions.len * skel.len());

	gltf::SkinBinding binding = rig::sparsify_skin(mem, dense, mesh.positions.len, skel.len(), 4)!!;
	defer binding.free(mem);

	rig::JointLimitSpec[] limits = rig::suggest_limits(mem, &skel);
	defer mem::free(limits);
	test::@check(limits.len == skel.len());

	rig::Pose pose = rig::rest_pose(mem, skel.len());
	defer pose.free(mem);
	pose.turn(1, { 1, 0, 0 }, 0.5f);
	rig::constrain_pose(&skel, limits, &pose);

	Matrix4f[] palette = rig::joint_palette(mem, &skel, pose)!!;
	defer mem::free(palette);

	Vec3f[] posed = mem::new_array(Vec3f, (sz)mesh.positions.len);
	defer mem::free(posed);
	rig::skin_positions(posed, mesh.positions, binding, palette)!!;
	foreach (p : posed)
	{
		test::@check(math::is_finite(p.x) && math::is_finite(p.y) && math::is_finite(p.z));
	}

	// Ensure collision::triangle_distance is directly reachable too.
	collision::TriangleVerts t0 = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } };
	collision::TriangleVerts t1 = { { 0, 0, 2 }, { 1, 0, 2 }, { 0, 1, 2 } };
	test::@check(math::abs(collision::triangle_distance(t0, t1) - 2.0f) < 1e-5f);
}
