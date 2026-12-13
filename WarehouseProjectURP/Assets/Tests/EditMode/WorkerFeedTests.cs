using System.Collections.Generic;
using System.Globalization;
using System.Threading;
using NUnit.Framework;
using UnityEngine;

/// <summary>ADR-070: the /sim/workers payload and the colour and marker of each worker class.</summary>
public class WorkerFeedTests
{
    [Test]
    public void One_message_names_each_worker_with_class_pose_and_speed()
    {
        var workers = new List<WorkerState>
        {
            new WorkerState("stepper", "reactive", 3.1, 0.2, -1.5708, 0.6),
            new WorkerState("human", "human", -1.25, 2.0, 0.0, 1.3),
        };
        Assert.AreEqual(
            "{\"t\":12.5,\"frame\":\"map\",\"workers\":[" +
            "{\"id\":\"stepper\",\"class\":\"reactive\",\"x\":3.1,\"y\":0.2,\"yaw\":-1.571,\"v\":0.6}," +
            "{\"id\":\"human\",\"class\":\"human\",\"x\":-1.25,\"y\":2,\"yaw\":0,\"v\":1.3}]}",
            WorkerFeed.ToJson(12.5, workers));
    }

    [Test]
    public void No_worker_is_an_empty_list()
    {
        Assert.AreEqual("{\"t\":0,\"frame\":\"map\",\"workers\":[]}", WorkerFeed.ToJson(0.0, new List<WorkerState>()));
        Assert.AreEqual("{\"t\":1,\"frame\":\"map\",\"workers\":[]}", WorkerFeed.ToJson(1.0, null));
    }

    [Test]
    public void Numbers_use_a_dot_whatever_the_culture_and_bad_numbers_become_zero()
    {
        CultureInfo before = Thread.CurrentThread.CurrentCulture;
        try
        {
            Thread.CurrentThread.CurrentCulture = new CultureInfo("de-DE");
            string json = WorkerFeed.ToJson(2.25, new List<WorkerState> { new WorkerState("a\"b", "x\\y", 0.5, double.NaN, 1.0, double.PositiveInfinity) });
            Assert.AreEqual("{\"t\":2.25,\"frame\":\"map\",\"workers\":[{\"id\":\"ab\",\"class\":\"xy\",\"x\":0.5,\"y\":0,\"yaw\":1,\"v\":0}]}", json);
        }
        finally
        {
            Thread.CurrentThread.CurrentCulture = before;
        }
    }

    [Test]
    public void Speed_is_distance_over_time_and_zero_without_time()
    {
        Assert.AreEqual(0.5, WorkerFeed.Speed(0, 0, 0.03, 0.04, 0.1), 1e-9);
        Assert.AreEqual(0.0, WorkerFeed.Speed(0, 0, 1, 1, 0.0), 1e-9);
        Assert.AreEqual(0.0, WorkerFeed.Speed(0, 0, 1, 1, -0.1), 1e-9);
    }

    [Test]
    public void Ids_are_the_names_made_unique_within_one_scenario()
    {
        var taken = new HashSet<string>();
        Assert.AreEqual("picker", WorkerFeed.UniqueId("picker", 0, taken));
        Assert.AreEqual("picker_1", WorkerFeed.UniqueId("picker", 1, taken));
        Assert.AreEqual("w2", WorkerFeed.UniqueId("", 2, taken));
        Assert.AreEqual("w3", WorkerFeed.UniqueId(null, 3, taken));
    }

    [Test]
    public void Each_class_has_its_own_okabe_ito_colour_and_its_own_shape()
    {
        string[] classes = { "reactive", "distracted", "non-reactive", "human" };
        string[] hex = { "009E73", "E69F00", "CC79A7", "0072B2" };
        var shapes = new HashSet<WorkerLook.Shape>();
        for (int i = 0; i < classes.Length; i++)
        {
            Assert.AreEqual(hex[i], ColorUtility.ToHtmlStringRGB(WorkerLook.ColorOf(classes[i])), classes[i]);
            Assert.AreNotEqual(WorkerLook.Shape.None, WorkerLook.ShapeOf(classes[i]));
            shapes.Add(WorkerLook.ShapeOf(classes[i]));
        }
        Assert.AreEqual(4, shapes.Count);
        Assert.AreEqual(WorkerLook.Shape.Circle, WorkerLook.ShapeOf("reactive"));
        Assert.AreEqual(WorkerLook.Shape.Triangle, WorkerLook.ShapeOf("distracted"));
        Assert.AreEqual(WorkerLook.Shape.Square, WorkerLook.ShapeOf("non-reactive"));
        Assert.AreEqual(WorkerLook.Shape.None, WorkerLook.ShapeOf("other"));
        Assert.AreEqual(WorkerLook.UnknownColor, WorkerLook.ColorOf(null));
    }
}
